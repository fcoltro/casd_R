//! Pure-Rust recursive-descent symbolic algebraic formula engine and topological
//! `ParamSheet` dependency evaluator for parametric CAD (`#![forbid(unsafe_code)]`, zero deps).

use std::collections::{HashMap, HashSet};
use std::f64::consts::{E, PI, TAU};
use std::fmt;

/// Error returned while lexing, parsing, or evaluating symbolic CAD formulas.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FormulaError {
    ParseError(String),
    UnknownVariable(String),
    UnknownFunction(String),
    InvalidArity {
        func: String,
        expected: usize,
        got: usize,
    },
    DivisionByZero,
    DomainError(String),
    CyclicDependency(Vec<String>),
}

impl fmt::Display for FormulaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ParseError(msg) => write!(f, "formula parse error: {msg}"),
            Self::UnknownVariable(name) => write!(f, "unknown variable '{name}'"),
            Self::UnknownFunction(name) => write!(f, "unknown function '{name}'"),
            Self::InvalidArity {
                func,
                expected,
                got,
            } => write!(
                f,
                "function '{func}' expects {expected} argument(s), got {got}"
            ),
            Self::DivisionByZero => write!(f, "division by zero in formula"),
            Self::DomainError(msg) => write!(f, "formula domain error: {msg}"),
            Self::CyclicDependency(chain) => {
                write!(f, "cyclic parameter dependency: {}", chain.join(" -> "))
            }
        }
    }
}

impl std::error::Error for FormulaError {}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    Comma,
}

fn tokenize(input: &str) -> Result<Vec<Token>, FormulaError> {
    let bytes = input.as_bytes();
    let mut i = 0;
    let mut tokens = Vec::new();
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        match b {
            b'+' => {
                tokens.push(Token::Plus);
                i += 1;
            }
            b'-' => {
                tokens.push(Token::Minus);
                i += 1;
            }
            b'*' => {
                tokens.push(Token::Star);
                i += 1;
            }
            b'/' => {
                tokens.push(Token::Slash);
                i += 1;
            }
            b'^' => {
                tokens.push(Token::Caret);
                i += 1;
            }
            b'(' => {
                tokens.push(Token::LParen);
                i += 1;
            }
            b')' => {
                tokens.push(Token::RParen);
                i += 1;
            }
            b',' => {
                tokens.push(Token::Comma);
                i += 1;
            }
            b'0'..=b'9' | b'.' => {
                let start = i;
                while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                    i += 1;
                }
                if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
                    let save = i;
                    i += 1;
                    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                        i += 1;
                    }
                    let exp_digits = i;
                    while i < bytes.len() && bytes[i].is_ascii_digit() {
                        i += 1;
                    }
                    if i == exp_digits {
                        i = save; // not a valid exponent, rewind
                    }
                }
                let slice = &input[start..i];
                let val: f64 = slice
                    .parse()
                    .map_err(|_| FormulaError::ParseError(format!("invalid number '{slice}'")))?;
                tokens.push(Token::Number(val));
            }
            b'a'..=b'z' | b'A'..=b'Z' | b'_' => {
                let start = i;
                while i < bytes.len()
                    && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_')
                {
                    i += 1;
                }
                tokens.push(Token::Ident(input[start..i].to_string()));
            }
            _ => {
                return Err(FormulaError::ParseError(format!(
                    "unexpected character '{}' at offset {i}",
                    b as char
                )));
            }
        }
    }
    Ok(tokens)
}

#[derive(Debug, Clone)]
enum Expr {
    Num(f64),
    Var(String),
    Neg(Box<Expr>),
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
    },
    Call {
        name: String,
        args: Vec<Expr>,
    },
}

#[derive(Debug, Clone, Copy)]
enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Pow,
}

struct Parser<'a> {
    tokens: &'a [Token],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn next(&mut self) -> Option<&Token> {
        let tok = self.tokens.get(self.pos);
        if tok.is_some() {
            self.pos += 1;
        }
        tok
    }

    fn parse_expr(&mut self) -> Result<Expr, FormulaError> {
        self.parse_add()
    }

    fn parse_add(&mut self) -> Result<Expr, FormulaError> {
        let mut lhs = self.parse_mul()?;
        while let Some(tok) = self.peek() {
            let op = match tok {
                Token::Plus => BinOp::Add,
                Token::Minus => BinOp::Sub,
                _ => break,
            };
            self.next();
            let rhs = self.parse_mul()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_mul(&mut self) -> Result<Expr, FormulaError> {
        let mut lhs = self.parse_unary()?;
        while let Some(tok) = self.peek() {
            let op = match tok {
                Token::Star => BinOp::Mul,
                Token::Slash => BinOp::Div,
                _ => break,
            };
            self.next();
            let rhs = self.parse_unary()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Expr, FormulaError> {
        match self.peek() {
            Some(Token::Plus) => {
                self.next();
                self.parse_unary()
            }
            Some(Token::Minus) => {
                self.next();
                Ok(Expr::Neg(Box::new(self.parse_unary()?)))
            }
            _ => self.parse_power(),
        }
    }

    fn parse_power(&mut self) -> Result<Expr, FormulaError> {
        let lhs = self.parse_primary()?;
        if matches!(self.peek(), Some(Token::Caret)) {
            self.next();
            // Right-associative exponentiation supporting unary exponents (e.g. 2^-3, 2^3^2)
            let rhs = self.parse_unary()?;
            return Ok(Expr::Binary {
                op: BinOp::Pow,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            });
        }
        Ok(lhs)
    }

    fn parse_primary(&mut self) -> Result<Expr, FormulaError> {
        match self.next().cloned() {
            Some(Token::Number(v)) => Ok(Expr::Num(v)),
            Some(Token::Ident(name)) => {
                if matches!(self.peek(), Some(Token::LParen)) {
                    self.next(); // consume '('
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        loop {
                            args.push(self.parse_expr()?);
                            if matches!(self.peek(), Some(Token::Comma)) {
                                self.next();
                            } else {
                                break;
                            }
                        }
                    }
                    if !matches!(self.next(), Some(Token::RParen)) {
                        return Err(FormulaError::ParseError(format!(
                            "missing ')' closing call to '{name}'"
                        )));
                    }
                    Ok(Expr::Call { name, args })
                } else {
                    Ok(Expr::Var(name))
                }
            }
            Some(Token::LParen) => {
                let inner = self.parse_expr()?;
                if !matches!(self.next(), Some(Token::RParen)) {
                    return Err(FormulaError::ParseError("missing closing ')'".into()));
                }
                Ok(inner)
            }
            Some(other) => Err(FormulaError::ParseError(format!(
                "unexpected token {other:?}"
            ))),
            None => Err(FormulaError::ParseError("unexpected end of formula".into())),
        }
    }
}

fn parse_ast(input: &str) -> Result<Expr, FormulaError> {
    let tokens = tokenize(input)?;
    if tokens.is_empty() {
        return Err(FormulaError::ParseError("empty formula".into()));
    }
    let mut parser = Parser {
        tokens: &tokens,
        pos: 0,
    };
    let expr = parser.parse_expr()?;
    if parser.pos != tokens.len() {
        return Err(FormulaError::ParseError(format!(
            "unexpected trailing token {:?}",
            tokens[parser.pos]
        )));
    }
    Ok(expr)
}

fn collect_vars(expr: &Expr, out: &mut HashSet<String>) {
    match expr {
        Expr::Num(_) => {}
        Expr::Var(name) => {
            out.insert(name.clone());
        }
        Expr::Neg(inner) => collect_vars(inner, out),
        Expr::Binary { lhs, rhs, .. } => {
            collect_vars(lhs, out);
            collect_vars(rhs, out);
        }
        Expr::Call { args, .. } => {
            for a in args {
                collect_vars(a, out);
            }
        }
    }
}

fn eval_ast(expr: &Expr, vars: &HashMap<String, f64>) -> Result<f64, FormulaError> {
    let val = match expr {
        Expr::Num(v) => *v,
        Expr::Var(name) => {
            if let Some(&v) = vars.get(name) {
                v
            } else {
                match name.to_ascii_lowercase().as_str() {
                    "pi" => PI,
                    "tau" => TAU,
                    "e" => E,
                    _ => return Err(FormulaError::UnknownVariable(name.clone())),
                }
            }
        }
        Expr::Neg(inner) => -eval_ast(inner, vars)?,
        Expr::Binary { op, lhs, rhs } => {
            let a = eval_ast(lhs, vars)?;
            let b = eval_ast(rhs, vars)?;
            match op {
                BinOp::Add => a + b,
                BinOp::Sub => a - b,
                BinOp::Mul => a * b,
                BinOp::Div => {
                    if b.abs() < 1e-300 {
                        return Err(FormulaError::DivisionByZero);
                    }
                    a / b
                }
                BinOp::Pow => a.powf(b),
            }
        }
        Expr::Call { name, args } => {
            let mut vals = Vec::with_capacity(args.len());
            for arg in args {
                vals.push(eval_ast(arg, vars)?);
            }
            let lower = name.to_ascii_lowercase();
            let check_arity = |expected: usize| -> Result<(), FormulaError> {
                if vals.len() != expected {
                    Err(FormulaError::InvalidArity {
                        func: name.clone(),
                        expected,
                        got: vals.len(),
                    })
                } else {
                    Ok(())
                }
            };
            match lower.as_str() {
                "sin" => {
                    check_arity(1)?;
                    vals[0].sin()
                }
                "cos" => {
                    check_arity(1)?;
                    vals[0].cos()
                }
                "tan" => {
                    check_arity(1)?;
                    vals[0].tan()
                }
                "asin" => {
                    check_arity(1)?;
                    if !(-1.0..=1.0).contains(&vals[0]) {
                        return Err(FormulaError::DomainError("asin argument out of [-1, 1]".into()));
                    }
                    vals[0].asin()
                }
                "acos" => {
                    check_arity(1)?;
                    if !(-1.0..=1.0).contains(&vals[0]) {
                        return Err(FormulaError::DomainError("acos argument out of [-1, 1]".into()));
                    }
                    vals[0].acos()
                }
                "atan" => {
                    check_arity(1)?;
                    vals[0].atan()
                }
                "atan2" => {
                    check_arity(2)?;
                    vals[0].atan2(vals[1])
                }
                "sqrt" => {
                    check_arity(1)?;
                    if vals[0] < 0.0 {
                        return Err(FormulaError::DomainError("sqrt of negative value".into()));
                    }
                    vals[0].sqrt()
                }
                "abs" => {
                    check_arity(1)?;
                    vals[0].abs()
                }
                "floor" => {
                    check_arity(1)?;
                    vals[0].floor()
                }
                "ceil" => {
                    check_arity(1)?;
                    vals[0].ceil()
                }
                "round" => {
                    check_arity(1)?;
                    vals[0].round()
                }
                "deg" => {
                    check_arity(1)?;
                    vals[0].to_degrees()
                }
                "rad" => {
                    check_arity(1)?;
                    vals[0].to_radians()
                }
                "ln" => {
                    check_arity(1)?;
                    if vals[0] <= 0.0 {
                        return Err(FormulaError::DomainError("ln argument must be > 0".into()));
                    }
                    vals[0].ln()
                }
                "log10" => {
                    check_arity(1)?;
                    if vals[0] <= 0.0 {
                        return Err(FormulaError::DomainError("log10 argument must be > 0".into()));
                    }
                    vals[0].log10()
                }
                "exp" => {
                    check_arity(1)?;
                    vals[0].exp()
                }
                "sign" => {
                    check_arity(1)?;
                    if vals[0] > 0.0 {
                        1.0
                    } else if vals[0] < 0.0 {
                        -1.0
                    } else {
                        0.0
                    }
                }
                "min" => {
                    check_arity(2)?;
                    vals[0].min(vals[1])
                }
                "max" => {
                    check_arity(2)?;
                    vals[0].max(vals[1])
                }
                "pow" => {
                    check_arity(2)?;
                    vals[0].powf(vals[1])
                }
                "hypot" => {
                    check_arity(2)?;
                    vals[0].hypot(vals[1])
                }
                _ => return Err(FormulaError::UnknownFunction(name.clone())),
            }
        }
    };
    if !val.is_finite() {
        return Err(FormulaError::DomainError("non-finite formula result".into()));
    }
    Ok(val)
}

/// Parses and evaluates a symbolic algebraic CAD expression against named scalar variables.
/// Supports `+`, `-`, `*`, `/`, right-associative `^`, unary `+/-`, parentheses, constants
/// (`pi`, `tau`, `e`), and scientific/trigonometric functions (`sin`, `cos`, `tan`, `asin`,
/// `acos`, `atan`, `atan2`, `sqrt`, `abs`, `min`, `max`, `pow`, `hypot`, `floor`, `ceil`,
/// `round`, `deg`, `rad`, `ln`, `log10`, `exp`, `sign`).
pub fn eval_formula(expr: &str, vars: &HashMap<String, f64>) -> Result<f64, FormulaError> {
    let ast = parse_ast(expr)?;
    eval_ast(&ast, vars)
}

#[derive(Debug, Clone)]
enum ParamEntry {
    Value(f64),
    Formula(String),
}

/// Parametric spreadsheet / equation manager supporting chained symbolic formulas with
/// automatic topological dependency ordering and cycle detection.
#[derive(Debug, Clone, Default)]
pub struct ParamSheet {
    entries: HashMap<String, ParamEntry>,
}

impl ParamSheet {
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets a constant numeric parameter value.
    pub fn set_value(&mut self, name: impl Into<String>, value: f64) -> &mut Self {
        self.entries.insert(name.into(), ParamEntry::Value(value));
        self
    }

    /// Sets a symbolic formula parameter (e.g. `"pitch_dia * sin(rad(20)) + 2 * wall"`).
    pub fn set_formula(&mut self, name: impl Into<String>, expr: impl Into<String>) -> &mut Self {
        self.entries
            .insert(name.into(), ParamEntry::Formula(expr.into()));
        self
    }

    /// Evaluates every parameter in dependency order, returning a resolved scalar map or
    /// `FormulaError::CyclicDependency` if a circular equation reference exists.
    pub fn evaluate_all(&self) -> Result<HashMap<String, f64>, FormulaError> {
        let mut names: Vec<String> = self.entries.keys().cloned().collect();
        names.sort();

        // Pre-parse all formula ASTs and collect their dependency sets
        let mut parsed: HashMap<String, Expr> = HashMap::new();
        let mut deps: HashMap<String, Vec<String>> = HashMap::new();
        for name in &names {
            if let ParamEntry::Formula(raw) = &self.entries[name] {
                let ast = parse_ast(raw)?;
                let mut vars = HashSet::new();
                collect_vars(&ast, &mut vars);
                let mut dep_list: Vec<String> = vars
                    .into_iter()
                    .filter(|v| self.entries.contains_key(v))
                    .collect();
                dep_list.sort();
                parsed.insert(name.clone(), ast);
                deps.insert(name.clone(), dep_list);
            }
        }

        // 3-color DFS topological sort (0 = unvisited, 1 = visiting, 2 = done)
        let mut state: HashMap<String, u8> = HashMap::new();
        let mut order: Vec<String> = Vec::with_capacity(names.len());
        let mut stack: Vec<String> = Vec::new();

        fn dfs(
            node: &str,
            deps: &HashMap<String, Vec<String>>,
            state: &mut HashMap<String, u8>,
            stack: &mut Vec<String>,
            order: &mut Vec<String>,
        ) -> Result<(), FormulaError> {
            match state.get(node).copied().unwrap_or(0) {
                2 => return Ok(()),
                1 => {
                    let start = stack.iter().position(|s| s == node).unwrap_or(0);
                    let mut cycle = stack[start..].to_vec();
                    cycle.push(node.to_string());
                    return Err(FormulaError::CyclicDependency(cycle));
                }
                _ => {}
            }
            state.insert(node.to_string(), 1);
            stack.push(node.to_string());
            if let Some(children) = deps.get(node) {
                for ch in children {
                    dfs(ch, deps, state, stack, order)?;
                }
            }
            stack.pop();
            state.insert(node.to_string(), 2);
            order.push(node.to_string());
            Ok(())
        }

        for name in &names {
            dfs(name, &deps, &mut state, &mut stack, &mut order)?;
        }

        let mut resolved: HashMap<String, f64> = HashMap::with_capacity(order.len());
        for name in order {
            match &self.entries[&name] {
                ParamEntry::Value(v) => {
                    if !v.is_finite() {
                        return Err(FormulaError::DomainError(format!(
                            "parameter '{name}' is non-finite"
                        )));
                    }
                    resolved.insert(name, *v);
                }
                ParamEntry::Formula(_) => {
                    let ast = &parsed[&name];
                    let val = eval_ast(ast, &resolved)?;
                    resolved.insert(name, val);
                }
            }
        }

        Ok(resolved)
    }

    /// Evaluates the sheet and returns the value of a single named parameter.
    pub fn evaluate_one(&self, name: &str) -> Result<f64, FormulaError> {
        let map = self.evaluate_all()?;
        map.get(name)
            .copied()
            .ok_or_else(|| FormulaError::UnknownVariable(name.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn symbolic_formula_precedence_functions_and_param_sheet_cycles() {
        let mut vars = HashMap::new();
        vars.insert("x".to_string(), 3.0);
        vars.insert("y".to_string(), 4.0);

        // Precedence, right-associative power, unary minus, and trig/hypot functions
        let v1 = eval_formula("2 + 3 * 4 - 2^3^2 / 64", &vars).unwrap();
        assert!((v1 - (2.0 + 12.0 - 512.0 / 64.0)).abs() < 1e-12);

        let v2 = eval_formula("-2^2 + hypot(x, y) * cos(rad(60))", &vars).unwrap();
        assert!((v2 - (-4.0 + 5.0 * 0.5)).abs() < 1e-12);

        // Parametric sheet topological evaluation
        let mut sheet = ParamSheet::new();
        sheet
            .set_formula("total_h", "flange_h + rib_h")
            .set_formula("rib_h", "width * tan(rad(30))")
            .set_formula("flange_h", "2 * wall + max(4, wall * 1.5)")
            .set_value("width", 30.0)
            .set_value("wall", 5.0);
        let vals = sheet.evaluate_all().unwrap();
        let expected_flange = 10.0 + 7.5;
        let expected_rib = 30.0 * (30.0_f64.to_radians()).tan();
        assert!((vals["total_h"] - (expected_flange + expected_rib)).abs() < 1e-11);

        // Cycle detection
        sheet.set_formula("a", "b + 1").set_formula("b", "c * 2").set_formula("c", "a - 3");
        let err = sheet.evaluate_all().unwrap_err();
        assert!(matches!(err, FormulaError::CyclicDependency(_)));
    }
}

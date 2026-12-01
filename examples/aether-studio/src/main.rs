mod document;
mod server;
mod ui;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut port = 8080u16;
    let mut open_browser = true;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--port" | "-p" => {
                if let Some(val) = args.get(i + 1)
                    && let Ok(p) = val.parse::<u16>()
                {
                    port = p;
                }
                i += 2;
            }
            "--no-open" => {
                open_browser = false;
                i += 1;
            }
            "--help" | "-h" => {
                println!("Aether Studio — Pure-Rust Direct-Modeling CAD Application");
                println!("Usage: cargo run --release -p aether-studio -- [--port <PORT>] [--no-open]");
                return;
            }
            _ => i += 1,
        }
    }

    if let Err(e) = server::serve(port, open_browser) {
        eprintln!("Failed to launch Aether Studio server: {e}");
        std::process::exit(1);
    }
}

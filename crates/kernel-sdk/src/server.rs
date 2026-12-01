use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::session::AetherSession;
use crate::workbench::{WorkbenchOutput, evaluate_workbench_json};
use crate::workbench_ui::workbench_html;

/// Shared mutable state for the live local CAD Workbench HTTP/1.1 server.
#[derive(Debug)]
struct ServerState {
    latest: WorkbenchOutput,
    session: AetherSession,
}

impl ServerState {
    fn new() -> Self {
        let initial = evaluate_workbench_json(r#"{"studio":"class_a","continuity":"G3"}"#);
        Self {
            latest: initial,
            session: AetherSession::new(),
        }
    }
}

fn send_http(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    extra_headers: &str,
    body: &[u8],
) -> io::Result<()> {
    let header = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n{extra_headers}\r\n",
        body.len()
    );
    stream.write_all(header.as_bytes())?;
    stream.write_all(body)?;
    stream.flush()
}

/// Parses a single HTTP/1.1 request and dispatches workbench evaluation, CAD export, or JSON-RPC.
fn handle_connection(mut stream: TcpStream, state: Arc<Mutex<ServerState>>) {
    let Ok(cloned) = stream.try_clone() else {
        return;
    };
    let mut reader = BufReader::new(cloned);

    // 1. Request line: `METHOD /path HTTP/1.1`
    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    let parts: Vec<&str> = request_line.split_whitespace().collect();
    if parts.len() < 2 {
        return;
    }
    let method = parts[0];
    let path = parts[1].split('?').next().unwrap_or(parts[1]);

    // 2. Parse HTTP headers to locate Content-Length
    let mut content_length = 0usize;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':')
            && k.eq_ignore_ascii_case("content-length")
        {
            content_length = v.trim().parse::<usize>().unwrap_or(0).min(1_048_576);
        }
    }

    // 3. Read request body if present
    let mut body_bytes = vec![0u8; content_length];
    if content_length > 0 && reader.read_exact(&mut body_bytes).is_err() {
        return;
    }
    let body_str = String::from_utf8_lossy(&body_bytes);

    // 4. Route dispatch
    match (method, path) {
        ("GET", "/") | ("GET", "/index.html") => {
            let _ = send_http(
                &mut stream,
                "200 OK",
                "text/html; charset=utf-8",
                "",
                workbench_html().as_bytes(),
            );
        }
        ("POST", "/api/eval") => {
            let output = evaluate_workbench_json(&body_str);
            let resp_json = output.to_api_json();
            if let Ok(mut guard) = state.lock() {
                guard.latest = output;
            }
            let _ = send_http(
                &mut stream,
                "200 OK",
                "application/json",
                "",
                resp_json.as_bytes(),
            );
        }
        ("POST", "/api/rpc") => {
            let resp = if let Ok(mut guard) = state.lock() {
                match guard.session.execute_json(&body_str) {
                    Ok(ok_json) => ("200 OK", ok_json),
                    Err(e) => ("400 Bad Request", format!(r#"{{"ok":false,"error":"{e}"}}"#)),
                }
            } else {
                ("500 Internal Server Error", r#"{"ok":false,"error":"lock poisoned"}"#.into())
            };
            let _ = send_http(&mut stream, resp.0, "application/json", "", resp.1.as_bytes());
        }
        ("GET", "/api/export/step") => {
            let payload = state
                .lock()
                .ok()
                .and_then(|g| g.latest.step_text.clone().map(|s| (g.latest.export_stem.clone(), s)));
            if let Some((stem, step)) = payload {
                let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.step\"\r\n");
                let _ = send_http(&mut stream, "200 OK", "application/step", &hdr, step.as_bytes());
            } else {
                let _ = send_http(
                    &mut stream,
                    "404 Not Found",
                    "text/plain",
                    "",
                    b"Current studio mode does not emit STEP (switch to Class-A, B-Rep, Fillet, or Polynomial SubD).",
                );
            }
        }
        ("GET", "/api/export/glb") => {
            let payload = state
                .lock()
                .ok()
                .map(|g| (g.latest.export_stem.clone(), g.latest.glb_bytes.clone()));
            if let Some((stem, glb)) = payload {
                let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.glb\"\r\n");
                let _ = send_http(&mut stream, "200 OK", "model/gltf-binary", &hdr, &glb);
            }
        }
        ("GET", "/api/export/stl") => {
            let payload = state
                .lock()
                .ok()
                .map(|g| (g.latest.export_stem.clone(), g.latest.stl_bytes.clone()));
            if let Some((stem, stl)) = payload {
                let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.stl\"\r\n");
                let _ = send_http(&mut stream, "200 OK", "application/octet-stream", &hdr, &stl);
            }
        }
        _ => {
            let _ = send_http(&mut stream, "404 Not Found", "text/plain", "", b"Not Found");
        }
    }
}

/// Starts a zero-dependency pure-Rust HTTP/1.1 Live Interactive CAD Studio Workbench server
/// on `127.0.0.1:<port>` (blocking accept loop, spawning a lightweight thread per request).
pub fn serve_workbench(port: u16) -> io::Result<()> {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    let listener = TcpListener::bind(addr)?;
    let local_addr = listener.local_addr()?;
    println!("=== Aether Kernel Live Interactive CAD Studio Workbench ===");
    println!("Listening on http://{local_addr}");
    println!("Routes: GET /  |  POST /api/eval  |  POST /api/rpc  |  GET /api/export/{{step,glb,stl}}");
    println!("Press Ctrl+C to stop.");

    let state = Arc::new(Mutex::new(ServerState::new()));
    for incoming in listener.incoming() {
        let Ok(stream) = incoming else {
            continue;
        };
        let st = Arc::clone(&state);
        thread::spawn(move || handle_connection(stream, st));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn http_request(addr: SocketAddr, req: &str) -> Vec<u8> {
        let mut s = TcpStream::connect(addr).unwrap();
        s.write_all(req.as_bytes()).unwrap();
        s.flush().unwrap();
        let mut buf = Vec::new();
        s.read_to_end(&mut buf).unwrap();
        buf
    }

    #[test]
    fn live_workbench_http_server_handles_ui_eval_rpc_and_cad_exports() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let state = Arc::new(Mutex::new(ServerState::new()));

        // Spawn bounded server accepting exactly 6 test requests on ephemeral loopback port
        let st_srv = Arc::clone(&state);
        let srv = thread::spawn(move || {
            for stream in listener.incoming().take(6).flatten() {
                handle_connection(stream, Arc::clone(&st_srv));
            }
        });

        // 1. GET / -> Live WebGL2 Workbench HTML
        let resp_home = http_request(addr, "GET / HTTP/1.1\r\nHost: localhost\r\n\r\n");
        let home_str = String::from_utf8_lossy(&resp_home);
        assert!(home_str.starts_with("HTTP/1.1 200 OK"));
        assert!(home_str.contains("Aether CAD Workbench"));

        // 2. POST /api/eval -> Live Class-A G3 recompute
        let eval_body = r#"{"studio":"class_a","continuity":"G3","crown_a":0.55,"cv_a":0.2,"fair":true}"#;
        let eval_req = format!(
            "POST /api/eval HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n{eval_body}",
            eval_body.len()
        );
        let resp_eval = http_request(addr, &eval_req);
        let eval_str = String::from_utf8_lossy(&resp_eval);
        assert!(eval_str.starts_with("HTTP/1.1 200 OK"));
        assert!(eval_str.contains("\"ok\":true"));
        assert!(eval_str.contains("\"has_step\":true"));

        // 3. GET /api/export/step -> ISO 10303-21 STEP AP242
        let resp_step = http_request(addr, "GET /api/export/step HTTP/1.1\r\nHost: localhost\r\n\r\n");
        let step_str = String::from_utf8_lossy(&resp_step);
        assert!(step_str.starts_with("HTTP/1.1 200 OK"));
        assert!(step_str.contains("ISO-10303-21;"));

        // 4. GET /api/export/glb -> Binary glTF 2.0 magic "glTF"
        let resp_glb = http_request(addr, "GET /api/export/glb HTTP/1.1\r\nHost: localhost\r\n\r\n");
        let sep = resp_glb.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        assert_eq!(&resp_glb[sep + 4..sep + 8], b"glTF");

        // 5. GET /api/export/stl -> Valid binary STL header
        let resp_stl = http_request(addr, "GET /api/export/stl HTTP/1.1\r\nHost: localhost\r\n\r\n");
        let sep_stl = resp_stl.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        assert!(resp_stl[sep_stl + 4..].starts_with(b"Aether Kernel Binary STL:"));

        // 6. POST /api/rpc -> AetherSession JSON-RPC
        let rpc_body = r#"{"op":"create_box","min":[0,0,0],"max":[2,2,2]}"#;
        let rpc_req = format!(
            "POST /api/rpc HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n{rpc_body}",
            rpc_body.len()
        );
        let resp_rpc = http_request(addr, &rpc_req);
        let rpc_str = String::from_utf8_lossy(&resp_rpc);
        assert!(rpc_str.starts_with("HTTP/1.1 200 OK"));
        assert!(rpc_str.contains("\"solid\":1"));

        srv.join().unwrap();
    }
}

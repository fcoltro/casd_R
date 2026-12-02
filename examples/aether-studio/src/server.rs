use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::document::{StudioDoc, failed_targets_json, solve_gcs_preview};
use crate::ui::studio_html;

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

fn parse_query_id(raw_target: &str) -> Option<u64> {
    let (_, query) = raw_target.split_once('?')?;
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=')
            && k == "id"
            && let Ok(id) = v.parse::<u64>()
        {
            return Some(id);
        }
    }
    None
}

fn parse_query_str(raw_target: &str, key: &str) -> Option<String> {
    let (_, query) = raw_target.split_once('?')?;
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=')
            && k == key
        {
            return Some(v.replace("%20", " "));
        }
    }
    None
}

fn handle_connection(mut stream: TcpStream, doc: Arc<Mutex<StudioDoc>>) {
    let Ok(cloned) = stream.try_clone() else {
        return;
    };
    let mut reader = BufReader::new(cloned);

    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    let parts: Vec<&str> = request_line.split_whitespace().collect();
    if parts.len() < 2 {
        return;
    }
    let method = parts[0];
    let raw_target = parts[1];
    let path = raw_target.split('?').next().unwrap_or(raw_target);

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
            content_length = v.trim().parse::<usize>().unwrap_or(0).min(16 * 1024 * 1024);
        }
    }

    let mut body_bytes = vec![0u8; content_length];
    if content_length > 0 && reader.read_exact(&mut body_bytes).is_err() {
        return;
    }
    let body_str = String::from_utf8_lossy(&body_bytes);

    match (method, path) {
        ("GET", "/") | ("GET", "/index.html") => {
            let _ = send_http(
                &mut stream,
                "200 OK",
                "text/html; charset=utf-8",
                "",
                studio_html().as_bytes(),
            );
        }
        ("GET", "/api/scene") => {
            let json = doc
                .lock()
                .map(|g| g.to_scene_json())
                .unwrap_or_else(|_| r#"{"ok":false,"error":"lock poisoned"}"#.into());
            let _ = send_http(&mut stream, "200 OK", "application/json", "", json.as_bytes());
        }
        ("POST", "/api/cmd") => {
            // Run on an isolated clone inside `catch_unwind` so a kernel panic can NEVER crash
            // the server or poison the document mutex!
            let snapshot = doc.lock().ok().map(|g| g.clone());
            let resp = if let Some(mut working) = snapshot {
                let outcome = catch_unwind(AssertUnwindSafe(|| working.execute_command(&body_str)));
                match outcome {
                    Ok(Ok(_)) => {
                        let json = working.to_scene_json();
                        if let Ok(mut guard) = doc.lock() {
                            *guard = working;
                        }
                        ("200 OK", json)
                    }
                    Ok(Err(e)) => (
                        "400 Bad Request",
                        format!(
                            r#"{{"ok":false,"error":"{}"{}}}"#,
                            kernel_sdk::viewer::escape_js(&e),
                            failed_targets_json(&body_str)
                        ),
                    ),
                    Err(_) => (
                        "500 Internal Server Error",
                        r#"{"ok":false,"error":"Kernel operation aborted safely (geometry limit reached — try smaller radius or undo)"}"#.into(),
                    ),
                }
            } else {
                (
                    "500 Internal Server Error",
                    r#"{"ok":false,"error":"lock unavailable"}"#.into(),
                )
            };
            let _ = send_http(&mut stream, resp.0, "application/json", "", resp.1.as_bytes());
        }
        ("POST", "/api/gcs") => {
            let (status, resp) = match catch_unwind(|| solve_gcs_preview(&body_str)) {
                Ok(Ok(ok_json)) => ("200 OK", ok_json),
                Ok(Err(e)) => (
                    "400 Bad Request",
                    format!(
                        r#"{{"ok":false,"error":"{}"}}"#,
                        kernel_sdk::viewer::escape_js(&e)
                    ),
                ),
                Err(_) => (
                    "500 Internal Server Error",
                    r#"{"ok":false,"error":"GCS solver aborted safely"}"#.into(),
                ),
            };
            let _ = send_http(&mut stream, status, "application/json", "", resp.as_bytes());
        }
        ("POST", "/api/import/step") => {
            let filename = parse_query_str(raw_target, "name").unwrap_or_else(|| "imported".into());
            let snapshot = doc.lock().ok().map(|g| g.clone());
            let resp = if let Some(mut working) = snapshot {
                let outcome = catch_unwind(AssertUnwindSafe(|| {
                    working.import_step(&filename, &body_str)
                }));
                match outcome {
                    Ok(Ok(_)) => {
                        let json = working.to_scene_json();
                        if let Ok(mut guard) = doc.lock() {
                            *guard = working;
                        }
                        ("200 OK", json)
                    }
                    Ok(Err(e)) => (
                        "400 Bad Request",
                        format!(
                            r#"{{"ok":false,"error":"{}"}}"#,
                            kernel_sdk::viewer::escape_js(&e)
                        ),
                    ),
                    Err(_) => (
                        "500 Internal Server Error",
                        r#"{"ok":false,"error":"STEP import aborted safely"}"#.into(),
                    ),
                }
            } else {
                (
                    "500 Internal Server Error",
                    r#"{"ok":false,"error":"lock unavailable"}"#.into(),
                )
            };
            let _ = send_http(&mut stream, resp.0, "application/json", "", resp.1.as_bytes());
        }
        ("GET", "/api/export/step") => {
            let id = parse_query_id(raw_target);
            let res = doc.lock().ok().map(|g| g.export_step(id));
            match res {
                Some(Ok((stem, text))) => {
                    let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.step\"\r\n");
                    let _ = send_http(&mut stream, "200 OK", "application/step", &hdr, text.as_bytes());
                }
                Some(Err(e)) => {
                    let _ = send_http(&mut stream, "400 Bad Request", "text/plain", "", e.as_bytes());
                }
                None => {
                    let _ = send_http(&mut stream, "500 Internal Server Error", "text/plain", "", b"lock error");
                }
            }
        }
        ("GET", "/api/export/glb") => {
            let id = parse_query_id(raw_target);
            let res = doc.lock().ok().map(|g| g.export_glb(id));
            match res {
                Some(Ok((stem, bytes))) => {
                    let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.glb\"\r\n");
                    let _ = send_http(&mut stream, "200 OK", "model/gltf-binary", &hdr, &bytes);
                }
                Some(Err(e)) => {
                    let _ = send_http(&mut stream, "400 Bad Request", "text/plain", "", e.as_bytes());
                }
                None => {}
            }
        }
        ("GET", "/api/export/stl") => {
            let id = parse_query_id(raw_target);
            let res = doc.lock().ok().map(|g| g.export_stl(id));
            match res {
                Some(Ok((stem, bytes))) => {
                    let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.stl\"\r\n");
                    let _ = send_http(&mut stream, "200 OK", "application/octet-stream", &hdr, &bytes);
                }
                Some(Err(e)) => {
                    let _ = send_http(&mut stream, "400 Bad Request", "text/plain", "", e.as_bytes());
                }
                None => {}
            }
        }
        ("GET", "/api/export/obj") => {
            let id = parse_query_id(raw_target);
            let res = doc.lock().ok().map(|g| g.export_obj(id));
            match res {
                Some(Ok((stem, text))) => {
                    let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.obj\"\r\n");
                    let _ = send_http(&mut stream, "200 OK", "text/plain", &hdr, text.as_bytes());
                }
                Some(Err(e)) => {
                    let _ = send_http(&mut stream, "400 Bad Request", "text/plain", "", e.as_bytes());
                }
                None => {}
            }
        }
        ("GET", "/api/export/svg") => {
            let id = parse_query_id(raw_target);
            let yaw = parse_query_str(raw_target, "yaw")
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(0.68);
            let pitch = parse_query_str(raw_target, "pitch")
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(0.52);
            let hidden = parse_query_str(raw_target, "hidden")
                .map(|s| s != "0" && s != "false")
                .unwrap_or(true);
            let res = doc.lock().ok().map(|g| g.export_svg(id, yaw, pitch, hidden));
            match res {
                Some(Ok((stem, svg))) => {
                    let hdr = format!("Content-Disposition: attachment; filename=\"{stem}.svg\"\r\n");
                    let _ = send_http(&mut stream, "200 OK", "image/svg+xml; charset=utf-8", &hdr, svg.as_bytes());
                }
                Some(Err(e)) => {
                    let _ = send_http(&mut stream, "400 Bad Request", "text/plain", "", e.as_bytes());
                }
                None => {}
            }
        }
        _ => {
            let _ = send_http(&mut stream, "404 Not Found", "text/plain", "", b"Not Found");
        }
    }
}

/// Runs the local Aether Studio HTTP/1.1 + WebGL2 server until interrupted.
pub fn serve(port: u16, open_browser: bool) -> io::Result<()> {
    let mut bound: Option<(TcpListener, u16)> = None;
    let mut last_err = None;
    for candidate in port..=port.saturating_add(10) {
        let addr: SocketAddr = ([127, 0, 0, 1], candidate).into();
        match TcpListener::bind(addr) {
            Ok(l) => {
                bound = Some((l, candidate));
                break;
            }
            Err(e) => last_err = Some(e),
        }
    }
    let (listener, actual_port) = match bound {
        Some(pair) => pair,
        None => return Err(last_err.unwrap_or_else(|| io::Error::other("failed to bind port"))),
    };

    let url = format!("http://127.0.0.1:{actual_port}");
    println!("=========================================================================");
    println!("  Aether Studio — Pure-Rust Direct-Modeling CAD Workbench");
    println!("  Open in browser: {url}");
    println!("  Shortcuts: 1-5 Modes | G/R/S Transform | E Extrude | B Fillet | P Pipe | L Loft | Alt+X Mirror | F Search | Shift+Q Pie");
    println!("  Press Ctrl+C to stop.");
    println!("=========================================================================");

    if open_browser {
        open_in_default_browser(&url);
    }

    let doc = Arc::new(Mutex::new(StudioDoc::new()));
    for incoming in listener.incoming() {
        let Ok(stream) = incoming else {
            continue;
        };
        let state = Arc::clone(&doc);
        let _ = thread::Builder::new()
            .name("aether-http".into())
            .stack_size(16 * 1024 * 1024)
            .spawn(move || handle_connection(stream, state));
    }
    Ok(())
}

fn open_in_default_browser(url: &str) {
    #[cfg(target_os = "windows")]
    let _ = std::process::Command::new("cmd")
        .args(["/C", "start", "", url])
        .spawn();
    #[cfg(target_os = "macos")]
    let _ = std::process::Command::new("open").arg(url).spawn();
    #[cfg(all(unix, not(target_os = "macos")))]
    let _ = std::process::Command::new("xdg-open").arg(url).spawn();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_server_serves_html_scene_cmd_and_exports_over_loopback() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
        let addr = listener.local_addr().unwrap();
        let doc = Arc::new(Mutex::new(StudioDoc::new()));

        let d_srv = Arc::clone(&doc);
        let handle = thread::spawn(move || {
            for _ in 0..5 {
                if let Ok((stream, _)) = listener.accept() {
                    handle_connection(stream, Arc::clone(&d_srv));
                }
            }
        });

        let send_req = |raw: &str| -> String {
            let mut s = TcpStream::connect(addr).expect("connect");
            s.write_all(raw.as_bytes()).unwrap();
            s.flush().unwrap();
            let mut buf = Vec::new();
            s.read_to_end(&mut buf).unwrap();
            String::from_utf8_lossy(&buf).into_owned()
        };

        // 1. GET /
        let html_resp = send_req("GET / HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(html_resp.starts_with("HTTP/1.1 200 OK"));
        assert!(html_resp.contains("Aether Studio"));

        // 2. GET /api/scene
        let scene_resp = send_req("GET /api/scene HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(scene_resp.contains("\"ok\":true"));
        assert!(scene_resp.contains("Shelled GCS Bracket"));

        // 3. POST /api/cmd (create a new Box)
        let cmd = r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":0.0,"y":4.0,"z":0.0}"#;
        let cmd_req = format!(
            "POST /api/cmd HTTP/1.1\r\nHost: localhost\r\nContent-Length: {}\r\n\r\n{cmd}",
            cmd.len()
        );
        let cmd_resp = send_req(&cmd_req);
        assert!(cmd_resp.starts_with("HTTP/1.1 200 OK"));
        assert!(cmd_resp.contains("Created Box"));

        // 4. GET /api/export/step?id=1
        let step_resp = send_req("GET /api/export/step?id=1 HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(step_resp.starts_with("HTTP/1.1 200 OK"));
        assert!(step_resp.contains("ISO-10303-21;"));

        // 5. GET /api/export/svg?yaw=0.72&pitch=0.48&hidden=1
        let svg_resp = send_req("GET /api/export/svg?yaw=0.72&pitch=0.48&hidden=1 HTTP/1.1\r\nHost: localhost\r\n\r\n");
        assert!(svg_resp.starts_with("HTTP/1.1 200 OK"));
        assert!(svg_resp.contains("<svg "));
        assert!(svg_resp.contains(r#"id="visible-lines""#));

        handle.join().unwrap();
    }
}

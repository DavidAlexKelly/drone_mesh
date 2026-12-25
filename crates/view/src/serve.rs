use crate::Board;
use anyhow::{Context, Result};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;
use std::time::Duration;

const PAGE: &str = include_str!("../assets/index.html");
const CODE: &str = include_str!("../assets/view.js");
const THREE: &str = include_str!("../assets/three.js");
/// Most pictures sent in one answer.
const BATCH: usize = 600;

/// Starts the server and returns its address. Only this computer can reach it.
pub fn serve(board: Arc<Board>, port: u16) -> Result<String> {
    let listener = TcpListener::bind(("127.0.0.1", port))
        .or_else(|_| TcpListener::bind(("127.0.0.1", 0)))
        .context("cannot start the viewer")?;
    let address = format!("http://127.0.0.1:{}", listener.local_addr()?.port());
    std::thread::spawn(move || {
        for s in listener.incoming().flatten() {
            let board = board.clone();
            std::thread::spawn(move || {
                let _ = answer(s, &board);
            });
        }
    });
    Ok(address)
}

fn answer(mut s: TcpStream, board: &Board) -> Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    let mut lines = BufReader::new(s.try_clone()?).lines();
    let first = lines.next().context("empty request")??;
    let mut host = String::new();
    for l in lines {
        let l = l?;
        if l.is_empty() {
            break;
        }
        if let Some((k, v)) = l.split_once(':') {
            if k.eq_ignore_ascii_case("host") {
                host = v.trim().to_string();
            }
        }
    }
    let path = first.split(' ').nth(1).unwrap_or("/");
    let (path, query) = path.split_once('?').unwrap_or((path, ""));
    // Another website's page must not be able to read this through a renamed address.
    let name = host.rsplit_once(':').map_or(host.as_str(), |h| h.0);
    if !first.starts_with("GET ") || !["127.0.0.1", "localhost"].contains(&name) {
        return send(&mut s, "403 Forbidden", "text/plain", "Not allowed");
    }
    const HTML: &str = "text/html; charset=utf-8";
    const JS: &str = "text/javascript; charset=utf-8";
    const JSON: &str = "application/json";
    match path {
        "/" => send(&mut s, "200 OK", HTML, PAGE),
        "/view.js" => send(&mut s, "200 OK", JS, CODE),
        "/three.js" => send(&mut s, "200 OK", JS, THREE),
        "/about" => {
            let text = board.about.lock().unwrap().clone();
            send(&mut s, "200 OK", JSON, if text.is_empty() { "null" } else { &text })
        }
        "/map" => {
            let text = board.map.lock().unwrap().clone();
            send(&mut s, "200 OK", JSON, if text.is_empty() { "null" } else { &text })
        }
        "/frames" => {
            let from: usize = query.strip_prefix("from=").and_then(|v| v.parse().ok()).unwrap_or(0);
            let (total, over) = board.state();
            // Copy only the pointers while holding the lock, so the simulation never waits long.
            let part: Vec<Arc<str>> = board.frames.lock().unwrap().iter().skip(from).take(BATCH).cloned().collect();
            let text = format!("{{\"from\":{from},\"total\":{total},\"over\":{over},\"frames\":[{}]}}", part.join(","));
            send(&mut s, "200 OK", JSON, &text)
        }
        _ => send(&mut s, "404 Not Found", "text/plain", "Not found"),
    }
}

fn send(s: &mut TcpStream, status: &str, kind: &str, body: &str) -> Result<()> {
    write!(
        s,
        "HTTP/1.1 {status}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    s.write_all(body.as_bytes())?;
    Ok(())
}

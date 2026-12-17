//! Fernsteuerung und Mitschrift für Prüfläufe ohne Tastatur. Alles ist abgeschaltet, solange
//! die Umgebungsvariablen fehlen; der Simulator verhält sich dann wie bisher.
//!
//!   SIM_STEUER=127.0.0.1:5006   Textbefehle als UDP-Datagramme:
//!                               `taste rechts|links|auf|ab|enter|esc|menue|seite_rechts|seite_links`,
//!                               `foto <datei.png>`, `roh <datei.rgb>`, `marke <text>`, `ende`
//!   SIM_TX_LOG=<datei>          vom Display gesendete CAN-Frames: `ms;art;kennung;daten`
//!   SIM_OHNE_TON=1              kein Audiogerät öffnen (Ton-Frames stehen weiter im TX-Log)

use corelib::{Frame, KeyEvent};
use std::{fs::File, io::Write, net::UdpSocket, path::PathBuf, time::Instant};

pub enum Command {
    Key(KeyEvent),
    Photo(PathBuf),
    Raw(PathBuf),
    Mark(String),
    Quit,
}

pub struct Remote {
    socket: Option<UdpSocket>,
    tx_log: Option<File>,
    start: Instant,
}

impl Remote {
    pub fn new() -> Self {
        let socket = std::env::var("SIM_STEUER").ok().map(|addr| {
            let socket = UdpSocket::bind(&addr).expect("Could not open control socket");
            socket
                .set_nonblocking(true)
                .expect("Could not set nonblocking");
            socket
        });
        let tx_log = std::env::var("SIM_TX_LOG")
            .ok()
            .map(|path| File::create(path).expect("Could not create tx log"));
        Remote {
            socket,
            tx_log,
            start: Instant::now(),
        }
    }

    pub fn sound_enabled() -> bool {
        std::env::var("SIM_OHNE_TON").is_err()
    }

    pub fn next(&self) -> Option<Command> {
        let mut buf = [0u8; 1024];
        let (cnt, _) = self.socket.as_ref()?.recv_from(&mut buf).ok()?;
        let text = String::from_utf8_lossy(&buf[..cnt]).into_owned();
        let (cmd, arg) = match text.trim().split_once(' ') {
            Some((cmd, arg)) => (cmd, arg.trim()),
            None => (text.trim(), ""),
        };
        match cmd {
            "taste" => Some(Command::Key(match arg {
                "auf" => KeyEvent::Rotary1Right,
                "ab" => KeyEvent::Rotary1Left,
                "links" => KeyEvent::Rotary2Left,
                "rechts" => KeyEvent::Rotary2Right,
                "enter" => KeyEvent::BtnEnc,
                "menue" => KeyEvent::BtnEncS3,
                "esc" => KeyEvent::BtnEsc,
                "seite_rechts" => KeyEvent::BtnEncPlusRotary2Right,
                "seite_links" => KeyEvent::BtnEncPlusRotary2Left,
                _ => {
                    eprintln!("Unknown key {:?}", arg);
                    return None;
                }
            })),
            "foto" => Some(Command::Photo(PathBuf::from(arg))),
            "roh" => Some(Command::Raw(PathBuf::from(arg))),
            "marke" => Some(Command::Mark(arg.to_string())),
            "ende" => Some(Command::Quit),
            _ => {
                eprintln!("Unknown command {:?}", text);
                None
            }
        }
    }

    /// Marke im TX-Log, um Abschnitte eines Laufs zu trennen
    pub fn mark(&mut self, text: &str) {
        if let Some(file) = self.tx_log.as_mut() {
            let _ = writeln!(file, "{};M;0;{}", self.start.elapsed().as_millis(), text);
        }
    }

    pub fn log_tx(&mut self, frame: &Frame) {
        if let Some(file) = self.tx_log.as_mut() {
            let ms = self.start.elapsed().as_millis();
            let (kind, id, can_frame) = match frame {
                Frame::Generic(f) => ("G", f.generic_id, &f.can_frame),
                Frame::Specific(f) => ("S", f.specific_id, &f.can_frame),
                Frame::Legacy(f) => ("L", f.id(), f),
                _ => return,
            };
            let _ = writeln!(
                file,
                "{};{};{:x};{}",
                ms,
                kind,
                id,
                hex::encode(can_frame.data())
            );
        }
    }
}

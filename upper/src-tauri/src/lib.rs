mod protocol;

use std::io::{Read, Write};
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;
use tauri::{Emitter, State};

struct SerialState {
    write_tx: Arc<Mutex<Option<mpsc::Sender<Vec<u8>>>>>,
    io_thread: Arc<Mutex<Option<std::thread::JoinHandle<()>>>>,
}

#[tauri::command]
fn list_ports() -> Result<Vec<String>, String> {
    let ports = serialport::available_ports().map_err(|e| e.to_string())?;
    Ok(ports.iter().map(|p| p.port_name.clone()).collect())
}

#[tauri::command]
fn connect_device(
    app: tauri::AppHandle,
    state: State<SerialState>,
    port_name: String,
    baudrate: u32,
) -> Result<bool, String> {
    let mut guard = state.write_tx.lock().map_err(|e| e.to_string())?;
    if guard.is_some() {
        return Err("串口已打开".into());
    }

    use serialport::{DataBits, FlowControl, Parity, StopBits};
    let mut port = serialport::new(&port_name, baudrate)
        .data_bits(DataBits::Eight)
        .stop_bits(StopBits::One)
        .parity(Parity::None)
        .flow_control(FlowControl::None)
        .timeout(Duration::from_millis(20))
        .open()
        .map_err(|e| format!("无法打开串口 {}: {}", port_name, e))?;

    let (write_tx, write_rx) = mpsc::channel::<Vec<u8>>();
    *guard = Some(write_tx.clone());

    // store old thread handle so we can join it on disconnect
    let mut io_guard = state.io_thread.lock().map_err(|e| e.to_string())?;

    // single I/O thread — owns the port, handles both read and write
    let handle = std::thread::spawn(move || {
        let mut buf = Vec::<u8>::new();
        loop {
            // drain pending writes with retry on Windows quirks
            let mut tx_closed = false;
            loop {
                match write_rx.try_recv() {
                    Ok(data) => {
                        let hex = hex_str(&data);
                        let mut written = 0usize;
                        let mut zero_streak = 0u8;
                        while written < data.len() {
                            match port.write(&data[written..]) {
                                Ok(n) if n > 0 => {
                                    written += n;
                                    zero_streak = 0;
                                }
                                Ok(_) => {
                                    zero_streak += 1;
                                    if zero_streak > 5 {
                                        eprintln!("[serial] write stalled after {written}/{total}",
                                            written = written, total = data.len());
                                        break;
                                    }
                                    std::thread::sleep(Duration::from_millis(1));
                                }
                                Err(e) => {
                                    eprintln!("[serial] write error: {e}");
                                    break;
                                }
                            }
                        }
                        if written > 0 {
                            port.flush().ok();
                            app.emit("serial-tx", &hex).ok();
                        }
                    }
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        tx_closed = true;
                        break;
                    }
                }
            }

            // sender dropped → exit thread, port will be dropped (closed)
            if tx_closed {
                break;
            }

            let mut tmp = [0u8; 256];
            match port.read(&mut tmp) {
                Ok(n) if n > 0 => {
                    buf.extend_from_slice(&tmp[..n]);
                    while let Some(pos) = buf.windows(2).position(|w| w == [0x0D, 0x0A]) {
                        let line: Vec<u8> = buf.drain(..pos).collect();
                        buf.drain(..2); // skip \r\n
                        if !line.is_empty() {
                            app.emit("serial-rx", hex_str(&line)).ok();
                        }
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(_) => break,
                _ => {}
            }
        }
    });

    *io_guard = Some(handle);
    Ok(true)
}

#[tauri::command]
fn disconnect_device(state: State<SerialState>) -> Result<bool, String> {
    // drop sender → I/O thread will detect Disconnected and exit
    {
        let mut guard = state.write_tx.lock().map_err(|e| e.to_string())?;
        *guard = None;
    }
    // wait for I/O thread to finish and close the port
    let mut io_guard = state.io_thread.lock().map_err(|e| e.to_string())?;
    if let Some(handle) = io_guard.take() {
        handle.join().map_err(|_| "IO thread panicked".to_string())?;
    }
    Ok(true)
}

fn hex_str(data: &[u8]) -> String {
    data.iter()
        .map(|b| format!("{:02X}", b))
        .collect::<Vec<_>>()
        .join(" ")
}

fn send_via_channel(state: &State<SerialState>, data: Vec<u8>) -> Result<(), String> {
    let guard = state.write_tx.lock().map_err(|e| e.to_string())?;
    let tx = guard.as_ref().ok_or("串口未打开")?;
    tx.send(data).map_err(|e| format!("发送失败: {e}"))
}

#[tauri::command]
fn write_param(state: State<SerialState>, id: u8, value: f64) -> Result<(), String> {
    let frame = protocol::build_param_write(id, value as f32);
    send_via_channel(&state, frame)
}

#[tauri::command]
fn write_params(state: State<SerialState>, params: Vec<(u8, f64)>) -> Result<u32, String> {
    let count = params.len() as u32;
    for (id, value) in &params {
        let frame = protocol::build_param_write(*id, *value as f32);
        send_via_channel(&state, frame)?;
    }
    Ok(count)
}

#[tauri::command]
fn write_file(path: String, content: String) -> Result<(), String> {
    std::fs::write(&path, content).map_err(|e| e.to_string())
}

#[tauri::command]
fn read_file(path: String) -> Result<String, String> {
    std::fs::read_to_string(&path).map_err(|e| e.to_string())
}

#[tauri::command]
fn send_raw(state: State<SerialState>, data: Vec<u8>) -> Result<(), String> {
    send_via_channel(&state, data)
}

#[tauri::command]
fn send_attitude(
    state: State<SerialState>,
    roll: f64,
    pitch: f64,
    yaw_rate: f64,
    throttle: f64,
) -> Result<(), String> {
    let frame = protocol::build_attitude_cmd(roll as f32, pitch as f32, yaw_rate as f32, throttle as f32);
    send_via_channel(&state, frame)
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    tauri::Builder::default()
        .plugin(tauri_plugin_shell::init())
        .plugin(tauri_plugin_dialog::init())
        .manage(SerialState {
            write_tx: Arc::new(Mutex::new(None)),
            io_thread: Arc::new(Mutex::new(None)),
        })
        .invoke_handler(tauri::generate_handler![
            list_ports,
            connect_device,
            disconnect_device,
            write_param,
            write_params,
            send_attitude,
            send_raw,
            write_file,
            read_file,
        ])
        .run(tauri::generate_context!())
        .expect("error while running tauri application");
}

"""Software rápido para testar um servo no GPIO 13 do ESP32 (-90° a +90°).

Uso:
  python sim/teste_gpio13.py
"""
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports

PORT = "COM4"
BAUD = 115200


def deg_to_us(deg: float) -> float:
    deg = max(-90.0, min(90.0, float(deg)))
    if deg >= 0.0:
        return 1500.0 + (deg / 90.0) * (2400.0 - 1500.0)
    return 1500.0 + (deg / 90.0) * (1500.0 - 544.0)


def main():
    ser = serial.Serial()
    ser.port = PORT
    ser.baudrate = BAUD
    ser.timeout = 0.05
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.dtr = False
    ser.rts = False

    root = tk.Tk()
    root.title("Teste Servo GPIO 13 (-90° a +90°)")
    root.geometry("460x220")
    root.configure(bg="#0f172a")
    root.resizable(False, False)

    deg_var = tk.DoubleVar(value=0.0)
    lbl_info = tk.Label(
        root, text="0.0°  |  1500 us  (COM4 -> GPIO 13)",
        font=("Consolas", 13, "bold"), fg="#38bdf8", bg="#0f172a"
    )
    lbl_info.pack(pady=(16, 8))

    def send_deg(val):
        d = float(val)
        u = deg_to_us(d)
        lbl_info.config(text=f"{d:+5.1f}°  |  {u:6.1f} us  (COM4 -> GPIO 13)")
        try:
            ser.write(f"T13:{u:.1f}\n".encode("ascii"))
        except Exception:
            pass

    slider = ttk.Scale(
        root, from_=-90.0, to=90.0, orient="horizontal",
        length=400, variable=deg_var, command=send_deg
    )
    slider.pack(pady=10)

    btns = tk.Frame(root, bg="#0f172a")
    btns.pack(pady=12)

    for txt, d in [("-90°", -90.0), ("-45°", -45.0), ("0° (Zero)", 0.0), ("+45°", 45.0), ("+90°", 90.0)]:
        tk.Button(
            btns, text=txt, font=("Segoe UI", 9, "bold"),
            bg="#1e293b" if d != 0.0 else "#16a34a", fg="#f8fafc",
            relief="flat", padx=10, pady=6,
            command=lambda ang=d: (deg_var.set(ang), send_deg(ang))
        ).pack(side="left", padx=4)

    def run_sweep():
        try:
            ser.write(b"TEST13\n")
        except Exception:
            pass

    tk.Button(
        root, text="Rodar Giro de Teste e Parar em 0°", font=("Segoe UI", 9, "bold"),
        bg="#0284c7", fg="#ffffff", relief="flat", padx=14, pady=6,
        command=run_sweep
    ).pack(pady=(2, 10))

    def on_close():
        try:
            ser.write(b"T13:1500.0\n")
            ser.close()
        except Exception:
            pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    send_deg(0.0)
    root.mainloop()


if __name__ == "__main__":
    main()

"""
Uji koneksi ESP32 tanpa UI.  pip install pyserial
Menampilkan semua balasan ESP32, mendeteksi reset, dan menggerakkan 1 servo pelan-pelan.
"""
import time
import serial
import serial.tools.list_ports

ports = [p.device for p in serial.tools.list_ports.comports()]
print("Port tersedia:", ports)
port = input("Port (mis. COM5): ").strip() or (ports[0] if ports else "")

ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = port, 115200, 0.05
ser.dtr = False
ser.rts = False
ser.open()

rx = ""
resets = 0
acks = 0


def pump(duration=0.0):
    """Baca serial selama 'duration' detik, cetak setiap baris utuh."""
    global rx, resets, acks
    end = time.time() + duration
    while True:
        rx += ser.read(256).decode(errors="ignore")
        while "\n" in rx:
            line, rx = rx.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            if line.startswith("READY"):
                resets += 1
                print(f"  >> {line}   (READY ke-{resets})")
            elif line.startswith("ACK"):
                acks += 1
            else:
                print("  ESP32:", line)
        if time.time() >= end:
            break


print("Menunggu READY (3 detik)...")
pump(3)
if resets == 0:
    print("Tidak ada READY: firmware v2 belum ter-upload, atau ESP32 tidak mengirim data.")

names = ["Base (13)", "Main (25)", "Fore (14)", "Grip (27)"]
pose = [90, 90, 90, 90]
while True:
    s = input("\nServo 0-3 untuk diuji (q = keluar): ").strip().lower()
    if s == "q":
        break
    if s not in "0123" or not s:
        continue
    j = int(s)
    sent = 0
    acks = 0
    r0 = resets
    print(f"Uji {names[j]}: 90 -> 120 -> 60 -> 90")
    path = list(range(90, 121, 2)) + list(range(120, 59, -2)) + list(range(60, 91, 2))
    for a in path:
        pose[j] = a
        ser.write(("%d,%d,%d,%d\n" % tuple(pose)).encode())
        sent += 1
        pump(0.04)
    pump(1.0)
    print(f"Terkirim {sent} perintah, ACK diterima {acks}, reset ESP32 selama uji: {resets - r0}")
    if resets - r0:
        print("  -> ESP32 RESET saat servo bergerak: masalah daya / GND / pin servo.")
    elif acks < sent:
        print("  -> Ada perintah yang tidak dibalas: cek kabel USB / baud rate.")
    else:
        print("  -> Komunikasi OK. Jika servo tetap tidak bergerak benar: cek kabel sinyal, GND, atau servo.")
ser.close()

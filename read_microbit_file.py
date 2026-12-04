
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

PORT = "COM4" \
""
BAUDRATE = 115200
DATA_DIR = Path("data")
FILE_NAME = "measurement.txt"
TIMEOUT = 30     

HEADER = ["alg", "t", "ev", "a", "b", "c", "x", "y", "h"]
EVENTS = {"START", "S", "P", "D", "M", "R", "E", "W", "K", "V", "F", "Q"} 

DEVICE_CODE = (
    "import os\n"
    "print('#FILES#'+';'.join('%%s=%%d'%%(n,os.size(n)) for n in os.listdir()))\n"
    "f=open('%s')\n"
    "while 1:\n"
    " l=f.readline()\n"
    " if not l:break\n"
    " print(l,end='')\n"
    "f.close()\n" % FILE_NAME
)

PROBE_CODE = (
    "import os\n"
    "n=0\n"
    "try:\n"
    " f=open('_probe.txt','w')\n"
    " for i in range(160):\n"
    "  f.write('x'*256)\n"
    "  n+=256\n"
    " f.close()\n"
    "except OSError:\n"
    " pass\n"
    "try:\n"
    " os.remove('_probe.txt')\n"
    "except OSError:\n"
    " pass\n"
    "print('#FREE#%d'%n)\n"
)


def free_space(ser):
   
    ser.write(PROBE_CODE.encode("utf-8"))
    ser.write(b"\x04")
    buf = read_until(ser, lambda b: b"OK" in b and b.split(b"OK", 1)[1].count(b"\x04") >= 2,
                     TIMEOUT, "szabad hely")
    out = buf.split(b"OK", 1)[1].split(b"\x04")[0].decode("utf-8", errors="replace")
    for line in out.splitlines():
        if line.startswith("#FREE#"):
            return int(line[6:])
    return None


def read_until(ser, done, timeout, what):
   
    buf = b""
    end = time.time() + timeout
    while time.time() < end:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            if done(buf):
                return buf
    raise TimeoutError("Nem jött válasz a micro:bittől (%s)." % what)


def read_file_from_microbit():
   
    with serial.Serial(PORT, BAUDRATE, timeout=1) as ser:
        print("Kapcsolódás a micro:bithez (%s)..." % PORT)
        time.sleep(0.5)
        ser.write(b"\r\x03\x03")         
        time.sleep(0.5)
        ser.reset_input_buffer()

        ser.write(b"\x01")               
        read_until(ser, lambda b: b"raw REPL" in b and b.endswith(b">"), 5, "nyers REPL")

        ser.write(DEVICE_CODE.encode("utf-8"))
        ser.write(b"\x04")           
        buf = read_until(ser, lambda b: b"OK" in b and b.split(b"OK", 1)[1].count(b"\x04") >= 2,
                         TIMEOUT, "fájl tartalma")
        free = None
        if b"ENOENT" in buf:
            time.sleep(0.3)
            ser.reset_input_buffer()
            try:
                free = free_space(ser)
            except TimeoutError:
                free = None

        ser.write(b"\x02")           

    out, err = buf.split(b"OK", 1)[1].split(b"\x04")[:2]
    out = out.decode("utf-8", errors="replace")
    err = err.decode("utf-8", errors="replace").strip()
    files = ""
    lines = out.splitlines()
    if lines and lines[0].startswith("#FILES#"):
        files = lines[0][len("#FILES#"):]
        out = "\n".join(lines[1:])
    print("Fájlok a micro:biten: %s" % (files.replace(";", ", ") or "(nincs)"))
    if err:
        if "ENOENT" in err:
            msg = "A micro:biten nincs %s.\n" % FILE_NAME
            if free is not None:
                msg += "Szabad hely a micro:biten: kb. %d bájt.\n" % free
                if free < 4000:
                    msg += ("=> MEGTELT A TÁRHELY: a robot nem tudja létrehozni a naplót.\n"
                            "   Töröld a projektből a nem használt modulokat (pl. nezha.py),\n"
                            "   majd töltsd fel újra a programot.")
                else:
                    msg += ("Hely van elég, tehát a robot nem nyitotta meg a naplót: futott-e az A gombbal,\n"
                            "nem lett-e újrafeltöltve vagy újraindítva + A gombbal felülírva a futás után?")
            raise FileNotFoundError(msg)
        raise RuntimeError("Hiba a micro:biten:\n" + err)
    return out


def parse(text):
  
    rows, bad = [], 0
    for line in text.splitlines():
        line = line.strip()
        if not line or line == ",".join(HEADER):
            continue
        parts = line.split(",")
        if len(parts) != len(HEADER) or parts[2] not in EVENTS:
            bad += 1
            continue
        try:
            int(parts[1])
            int(parts[6]), int(parts[7]), int(parts[8])
        except ValueError:
            bad += 1
            continue
        if parts[2] == "P" and len(parts[3].split(";")) != 36:
            bad += 1
            continue
        rows.append(parts)
    return rows, bad


def summary(rows, bad):
   
    count = {e: 0 for e in EVENTS}
    for r in rows:
        count[r[2]] += 1
    obstacle_stops = sum(1 for r in rows if r[2] == "M" and r[4] == "O")
    path_cm = sum(int(r[3]) for r in rows if r[2] == "M" and r[3])
    end = [r for r in rows if r[2] == "E"]

    print()
    print("==============================")
    print("Algoritmus:        %s" % rows[0][0])
    print("Futás hossza:      %.1f s" % (int(rows[-1][1]) / 1000))
    print("Szkennelések:      %d" % count["S"])
    print("Döntések:          %d" % count["D"])
    print("Haladások:         %d (ebből akadály miatt megállt: %d)" % (count["M"], obstacle_stops))
    print("Tolatások:         %d" % count["R"])
    print("Becsült úthossz:   %d cm" % path_cm)
    print("Eredmény:          %s" % (end[-1][3] if end else "-"))
    if count["Q"]:
        print("Falmérések (WF):   %d" % count["Q"])
    if count["V"]:
        print("Sebességparancsok: %d" % count["V"])
    if count["F"]:
        print("Szenzorfej-mozgások: %d" % count["F"])
    if count["K"]:
        tot = [0, 0, 0]
        for r in rows:
            if r[2] == "K":
                for i in range(3):
                    tot[i] += abs(int(r[3 + i] or 0))
        print("Kerekek összesen:  A %d°, B %d°, C %d° (abszolút elfordulás)" % tuple(tot))
    if bad:
        print("Hibás sorok:       %d (kihagyva)" % bad)
    print("==============================")
    if not end:
        print("FIGYELEM: nincs E (vége) sor. A fájl valószínűleg nem lett lezárva")
        print("(a robotot B gomb nélkül kapcsolták ki), a futás vége hiányozhat.")


def save(rows, label):
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    name = "%s_%s%s.csv" % (rows[0][0], stamp, "_" + label if label else "")
    path = DATA_DIR / name
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(rows)
  
    mdir = DATA_DIR / "motorok"
    base = name[:-4]
    for ev, fname, head in (("V", "_sebessegparancsok.csv", ["t_ms", "A_seb", "B_seb", "C_seb"]),
                            ("K", "_kerekek.csv", ["t_ms", "A_fok", "B_fok", "C_fok"]),
                            ("F", "_szenzorfej.csv", ["t_ms", "irany", "fok", "-"])):
        sel = [r for r in rows if r[2] == ev]
        if sel:
            mdir.mkdir(parents=True, exist_ok=True)
            with open(mdir / (base + fname), "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(head + ["x", "y", "h"])
                w.writerows([[r[1], r[3], r[4], r[5], r[6], r[7], r[8]] for r in sel])
    return path


def main():
    try:
        text = read_file_from_microbit()
    except (serial.SerialException, TimeoutError, FileNotFoundError, RuntimeError) as e:
        print("\nHIBA:", e)
        sys.exit(1)

    rows, bad = parse(text)
    if not rows:
        print("\nHIBA: nem találtunk mérési adatot. A kapott szöveg:\n")
        print(text)
        sys.exit(1)

    summary(rows, bad)

    label = input("\nPálya neve vagy megjegyzés a fájlnévhez (Enter = kihagy): ").strip()
    label = "".join(ch if ch.isalnum() else "-" for ch in label)
    path = save(rows, label)
    print("Mentve: %s" % path)


if __name__ == "__main__":
    main()
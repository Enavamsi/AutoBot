#!/usr/bin/env python3
"""
port_hunter.py - find the RPLidar and the ESP32 among the USB serial ports and create
/tmp/rplidar and /tmp/esp32_base.

Both devices are identified POSITIVELY (nothing is ever guessed by elimination):
  * ESP32   : prints text telemetry lines starting with "D," or "I," (also "DATA," for old firmware).
              This step only LISTENS - nothing is written to the ESP32.
  * RPLidar : answers the GET_DEVICE_INFO command (A5 50) with the descriptor A5 5A 14 00 00 00 04.
              Only ports that are NOT the ESP32 are tested (tries 115200 then 256000 baud).
A port that matches neither is reported as UNKNOWN. Old symlinks are removed first, so a failed
run can never leave a stale (swapped) link behind.

Run it BEFORE launching ROS - no other program may have the ports open.
    python3 port_hunter.py
Options: --ports /dev/ttyUSB0 /dev/ttyUSB1   --retries 5   --link-dir /tmp
"""
import argparse
import glob
import os
import sys
import time

import serial

LIDAR_STOP = b'\xa5\x25'
LIDAR_GET_INFO = b'\xa5\x50'
LIDAR_DESC = bytes([0xA5, 0x5A, 0x14, 0x00, 0x00, 0x00, 0x04])
ESP_PREFIXES = (b'D,', b'I,', b'DATA,')
ESP_BAUD = 115200
LIDAR_BAUDS = (115200, 256000)
ESP_LISTEN_S = 4.0


def is_esp32(port):
    """Listen only. True if a text telemetry line from the ESP32 firmware shows up."""
    try:
        with serial.Serial(port, ESP_BAUD, timeout=0.1) as s:
            buf = b''
            end = time.time() + ESP_LISTEN_S      # ESP32 resets when the port opens: give it time to boot
            while time.time() < end:
                buf += s.read(1024)
                if len(buf) > 65536:
                    buf = buf[-4096:]
                for line in (b'\n' + buf).split(b'\n'):
                    if line.startswith(ESP_PREFIXES):
                        return True
    except Exception as e:
        print(f'    [!] cannot open {port}: {e}')
    return False


def is_rplidar(port):
    """Ask the device for its info. Returns the baud rate that worked, or None."""
    for baud in LIDAR_BAUDS:
        try:
            with serial.Serial(port, baud, timeout=1.0) as s:
                s.write(LIDAR_STOP)               # leave scan mode if a crashed node left it running
                time.sleep(0.1)
                s.reset_input_buffer()
                s.write(LIDAR_GET_INFO)
                data = s.read(27)                 # 7-byte descriptor + 20-byte payload
            if LIDAR_DESC in data:
                return baud
        except Exception as e:
            print(f'    [!] cannot open {port}: {e}')
            return None
    return None


def link(target, path):
    if os.path.lexists(path):
        os.unlink(path)
    os.symlink(target, path)


def run_once(ports, link_dir):
    esp_link = os.path.join(link_dir, 'esp32_base')
    lidar_link = os.path.join(link_dir, 'rplidar')
    for p in (esp_link, lidar_link):              # never keep stale links
        if os.path.lexists(p):
            os.unlink(p)

    esp_port = None
    print('Step 1: listening for the ESP32 (read-only)...')
    for port in ports:
        print(f'  probing {port}')
        if is_esp32(port):
            print(f'    [+] ESP32 on {port}')
            esp_port = port
            break

    print('Step 2: asking the remaining ports for RPLidar device info...')
    lidar_port, lidar_baud = None, None
    for port in ports:
        if port == esp_port:
            continue
        print(f'  probing {port}')
        baud = is_rplidar(port)
        if baud:
            print(f'    [+] RPLidar on {port} (baud {baud})')
            lidar_port, lidar_baud = port, baud
            break
        print('    [-] no RPLidar answer (UNKNOWN)')

    if esp_port and lidar_port:
        link(esp_port, esp_link)
        link(lidar_port, lidar_link)
        print(f'\nSuccess: {esp_link} -> {esp_port}   {lidar_link} -> {lidar_port}')
        if lidar_baud != 115200:
            print(f'NOTE: this lidar answers at {lidar_baud} baud, not 115200 - '
                  f'launch it with serial_baudrate:={lidar_baud}')
        return True
    print(f'\nNot found: esp32={esp_port} rplidar={lidar_port}')
    if not esp_port:
        print('  - ESP32 printed no "D,"/"I," lines. Is it powered, flashed with the new firmware, on this Pi?')
    if not lidar_port:
        print('  - No port answered as an RPLidar. Check its USB cable/power and that the motor board is plugged in.')
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ports', nargs='*', default=None)
    ap.add_argument('--retries', type=int, default=5)
    ap.add_argument('--link-dir', default='/tmp')
    a = ap.parse_args()

    for attempt in range(1, a.retries + 1):
        ports = a.ports if a.ports else sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        print(f'--- attempt {attempt}/{a.retries}: ports = {ports}')
        if len(ports) >= 2 and run_once(ports, a.link_dir):
            return 0
        if len(ports) < 2:
            print(f'Only {len(ports)} serial port(s) found, need 2.')
        time.sleep(2)
    return 1


if __name__ == '__main__':
    sys.exit(main())

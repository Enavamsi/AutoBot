import serial
import glob
import os
import time

def identify_ports():
    while True:
        ports = glob.glob('/dev/ttyUSB*')
        esp_port, lidar_port = None, None

        if len(ports) < 2:
            print(f"Error: Found only {len(ports)} USB devices. Retrying...")
            time.sleep(2)
            continue

        for port in ports:
            print(f"Probing {port}...")
            try:
                ser = serial.Serial(port, 115200, timeout=0.5)
                found_esp = False
                start_time = time.time()
                
                while time.time() - start_time < 3.0:
                    raw = ser.readline()
                    try:
                        # Strict text decode. LiDAR binary will fail instantly here.
                        text = raw.decode('ascii').strip()
                        if text.startswith('D,') or text.startswith('I,'):
                            found_esp = True
                            break
                    except UnicodeDecodeError:
                        pass # Caught binary data, safely ignore it
                        
                ser.close()

                if found_esp:
                    print(f"  [+] ESP32 detected on {port}")
                    esp_port = port
                else:
                    print(f"  [+] RPLidar detected on {port}")
                    lidar_port = port
                    
            except Exception as e:
                print(f"  [!] Error opening {port}: {e}")

        # Ensure both were found and they aren't the same port
        if esp_port and lidar_port and esp_port != lidar_port:
            os.system(f'ln -sf {esp_port} /tmp/esp32_base')
            os.system(f'ln -sf {lidar_port} /tmp/rplidar')
            print("\nSuccess! Symlinks created in /tmp/")
            break
        else:
            print("\nFailed to map both ports correctly. Retrying...\n")
            time.sleep(2)

if __name__ == '__main__':
    identify_ports()
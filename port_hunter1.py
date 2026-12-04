import serial
import glob
import os
import time

def identify_ports():
    ports = glob.glob('/dev/ttyUSB*')
    esp_port = None
    lidar_port = None

    if len(ports) < 2:
        print(f"Error: Found only {len(ports)} USB devices. Need 2.")
        return

    for port in ports:
        print(f"Probing {port}...")
        try:
            # Open with a fast timeout for continuous reading
            ser = serial.Serial(port, 115200, timeout=0.1)
            
            found_esp = False
            start_time = time.time()
            
            # Listen actively for up to 4 seconds to catch the ESP32 after it boots
            while time.time() - start_time < 4.0:
                data = ser.read(1024)
                if b'DATA,' in data:
                    found_esp = True
                    break
                    
            ser.close()

            if found_esp:
                print(f"  [+] ESP32 detected on {port}")
                esp_port = port
            else:
                print(f"  [+] RPLidar detected on {port}")
                lidar_port = port
                
        except Exception as e:
            print(f"  [!] Error opening {port}: {e}")

    if esp_port and lidar_port:
        os.system(f'ln -sf {esp_port} /tmp/esp32_base')
        os.system(f'ln -sf {lidar_port} /tmp/rplidar')
        print("\nSuccess! Symlinks created in /tmp/")
    else:
        print("\nFailed to map both ports correctly.")

if __name__ == '__main__':
    identify_ports()

#!/usr/bin/env python3
"""Find which serial port is the DaNI MCU (STM32) and which is the YDLidar.

Both USB-UART bridges on DaNI are Silicon Labs CP2102 with the same serial
number (0001), so /dev/serial/by-id cannot tell them apart. This script asks
each port directly:

  * MCU    -> 115200 baud, sends "VEL/\\r", expects "VEL,..." or "ENC,..."
  * LiDAR  -> 512000 baud (TG series; 230400/128000/115200 also tried),
              sends the YDLidar "get device info" command (A5 90),
              expects the A5 5A response header.

Run it with the launch stopped (a port held by another process cannot be
probed):

    ros2 run ros_dani find_ports.py            # every /dev/ttyUSB* and /dev/ttyACM*
    ros2 run ros_dani find_ports.py /dev/ttyUSB1

It prints the stable /dev/serial/by-path name of each port, ready to pass as
port:= and lidar_port:= to the launch files.
"""
import glob
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('pyserial is missing: sudo apt install python3-serial')

MCU_BAUD = 115200
LIDAR_BAUDS = (512000, 230400, 128000, 115200)
YD_STOP = b'\xa5\x65'
YD_INFO = b'\xa5\x90'
YD_HEADER = b'\xa5\x5a'


def open_port(path, baud):
    s = serial.Serial()
    s.port = path
    s.baudrate = baud
    s.timeout = 0.1
    s.dsrdtr = False
    s.rtscts = False
    s.open()
    return s


def read_for(s, seconds):
    data = b''
    end = time.time() + seconds
    while time.time() < end:
        data += s.read(256)
    return data


def probe_mcu(path):
    with open_port(path, MCU_BAUD) as s:
        s.reset_input_buffer()
        for _ in range(3):
            s.write(b'VEL/\r')
            data = read_for(s, 0.5)
            text = data.decode('ascii', 'replace')
            if 'VEL,' in text or 'ENC,' in text:
                line = next(l for l in text.replace('\r', '\n').split('\n')
                            if l.startswith(('VEL,', 'ENC,')))
                return True, line.strip()
        return False, '%d bytes received' % len(data)


def probe_lidar(path):
    for baud in LIDAR_BAUDS:
        with open_port(path, baud) as s:
            s.write(YD_STOP)
            time.sleep(0.05)
            s.reset_input_buffer()
            s.write(YD_INFO)
            data = read_for(s, 0.5)
            i = data.find(YD_HEADER)
            if i >= 0:
                info = data[i + 7:i + 27]
                desc = 'baud %d' % baud
                if len(info) >= 4:
                    desc += ', model %d, fw %d.%d, hw %d' % (
                        info[0], info[2], info[1], info[3])
                return True, desc
    return False, 'no YDLidar answer'


def by_path(dev):
    real = os.path.realpath(dev)
    for link in sorted(glob.glob('/dev/serial/by-path/*')):
        if os.path.realpath(link) == real:
            return link
    return dev


def main():
    ports = sys.argv[1:] or sorted(glob.glob('/dev/ttyUSB*') +
                                   glob.glob('/dev/ttyACM*'))
    if not ports:
        sys.exit('No /dev/ttyUSB* or /dev/ttyACM* found. Is anything plugged in?')

    found = {}
    for dev in ports:
        name = '%s (%s)' % (dev, by_path(dev))
        try:
            ok, msg = probe_mcu(dev)
            if ok:
                print('%s: DaNI MCU      -> %s' % (name, msg))
                found['port'] = by_path(dev)
                continue
            ok, lmsg = probe_lidar(dev)
            if ok:
                print('%s: YDLidar       -> %s' % (name, lmsg))
                found['lidar_port'] = by_path(dev)
                continue
            print('%s: no answer     -> MCU: %s; LiDAR: %s' % (name, msg, lmsg))
        except (serial.SerialException, OSError) as e:
            print('%s: cannot open   -> %s (stop the launch / check dialout group)'
                  % (name, e))

    print()
    if found:
        print('Launch arguments:')
        print('  ' + ' '.join('%s:=%s' % kv for kv in sorted(found.items())))
    if 'port' not in found:
        print('MCU not found: check that the board is powered and flashed with the '
              'current firmware, and the bridge wiring: bridge TX -> PB11 (RX3), '
              'bridge RX -> PB10 (TX3), common GND.')
    if 'lidar_port' not in found:
        print('LiDAR not found: check its power (TG series needs the extra 5 V USB '
              'on the adapter) and the adapter cable.')


if __name__ == '__main__':
    main()

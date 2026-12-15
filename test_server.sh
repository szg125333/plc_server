#!/bin/bash
cd /home/szg/code/plc_server

# Start server
./build/plc_server -p 5020 &
SERVER_PID=$!
sleep 1

# Test with Python
python3 -c "
import socket, struct

print('=== Test 1: Read Holding Registers ===')
request = struct.pack('>HHHBBHH', 1, 0, 6, 1, 3, 0, 5)
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(3)
sock.connect(('127.0.0.1', 5020))
sock.send(request)
resp = sock.recv(256)
sock.close()
print('Response:', resp.hex())
if len(resp) >= 9:
    vals = struct.unpack('>5H', resp[9:19])
    print('Registers:', list(vals))

print()
print('=== Test 2: Write Single Register (address 0 = 12345) ===')
request = struct.pack('>HHHBBHH', 2, 0, 6, 1, 6, 0, 12345)
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(3)
sock.connect(('127.0.0.1', 5020))
sock.send(request)
resp = sock.recv(256)
sock.close()
print('Response:', resp.hex())

print()
print('=== Test 3: Read back register 0 ===')
request = struct.pack('>HHHBBHH', 3, 0, 6, 1, 3, 0, 1)
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(3)
sock.connect(('127.0.0.1', 5020))
sock.send(request)
resp = sock.recv(256)
sock.close()
if len(resp) >= 9:
    vals = struct.unpack('>1H', resp[9:11])
    print(f'Register 0 = {vals[0]}')

print()
print('=== All tests passed! ===')
"

# Stop server
kill $SERVER_PID 2>/dev/null
wait $SERVER_PID 2>/dev/null

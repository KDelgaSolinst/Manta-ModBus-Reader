import serial
from serial.tools import list_ports

import time
from time import sleep

from datetime import datetime

import sys

import struct

Debug = False
Human = False #seperate by tab or comma

Params = ['Temp_C', 'Temp_F', 'pH', 'Cond', 'Turb', 'HDO%', 'HDOpp'] #enter parameters here


table = {name: 0.0 for name in Params} #creates dictionary of params and data

# BR = [300, 1200, 2400, 4800, 9600, 19200, 38400, 115200]

# -----------------------------------------------
def modbusCrc(msg:str) -> int:
# -----------------------------------------------
    crc = 0xFFFF
    for n in range(len(msg)):
        crc ^= msg[n]
        for i in range(8):
            if crc & 1:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc
    
# -----------------------------------------------
def modbusRd(port, devAddr:int, memAddr:int, numRegs:int, timeout:int=5):
# -----------------------------------------------
    rqMsg = ""
    rqMsg += '%02X' % devAddr       # device address
    rqMsg += '%02X' % 3             # command
    rqMsg += '%04X' % memAddr       # mem address
    rqMsg += '%04X' % numRegs   # num "elements"
    
    crc=modbusCrc(bytes.fromhex(rqMsg))
    
    rqMsg += '%02X' % ((crc >> 0) & 0x00FF)
    rqMsg += '%02X' % ((crc >> 8) & 0x00FF)

    err = 0
    rtnDevAddr = 1
    rtnMemAddr = 2
    rtnNumBytes = 3
    rtnData = ''
    
    if Debug:
        print(f"Packet: {rqMsg}")
    
    try:
        # Clear input/output buffers
        port.reset_input_buffer()
        port.reset_output_buffer()
        
        # Convert hex string to bytes and write to port
        port.write(bytes.fromhex(rqMsg))
        
        # Set timeout for response
        port.timeout = timeout
        
        # Read response
        # Modbus RTU response for function code 3 typically:
        # [devAddr (1 byte), function (1 byte), byte count (1 byte), data (n bytes), CRC (2 bytes)]

        response = port.read(3 + numRegs * 2 + 2)  # numElements * 2 for 16-bit registers
        # if memAddr == 0x010A:
        #     print(f"Temp response: {response} | {response.hex().upper()}")

        if Debug:
            print(f"response: {response}")

        if len(response) < 5:  # Minimum response length (addr + func + byte count + CRC)
            err = -1
            rtnNumBytes = len(response)
            return err, rtnDevAddr, rtnMemAddr, rtnNumBytes, rtnData
            
        # Convert response to hex string
        
        resp_hex = response.hex().upper()
        
        if Debug:
            print(f"in Hex: {resp_hex}")

        # Parse response
        rtnDevAddr = int(resp_hex[0:2], 16)
        
        function_code = int(resp_hex[2:4], 16)
        rtnNumBytes = int(resp_hex[4:6], 16)
        data_end = 6 + rtnNumBytes * 2  # Data field end index        
        rtnData = resp_hex[6:data_end]
        

        if Debug:
            print(f'Address: {rtnDevAddr} | Func Code: {function_code} | #BytesRtn: {rtnNumBytes} | Data_end: {data_end} | Data_Rtn: {rtnData} | DataHex {resp_hex}')    
        
        # Verify CRC
        received_crc = int(resp_hex[data_end:data_end + 4], 16)
        calculated_crc = modbusCrc(bytes.fromhex(resp_hex[:data_end]))
        calculated_crc = (calculated_crc & 0xFF00)/256 + (calculated_crc & 0x00FF)*256 # swap bytes
        if received_crc != calculated_crc:
            err = -2
            print(f"RxCRC: {hex(received_crc)} CalcCRC: {hex(calculated_crc)}")
            return err, rtnDevAddr, rtnMemAddr, rtnNumBytes, rtnData
            
        # Check if function code indicates an error (0x83)
        if function_code != 3:
            err = -3
            return err, rtnDevAddr, rtnMemAddr, rtnNumBytes, rtnData
            
        return err, rtnDevAddr, rtnMemAddr, rtnNumBytes, rtnData
        
    except Exception as e:
        #print(f"MBError: {e}:{resp_hex}")
        err = -4
        return err, rtnDevAddr, rtnMemAddr, rtnNumBytes, rtnData
    
# -----------------------------------------------
def list_available_ports(show):
# -----------------------------------------------
    """List all available serial ports."""
    ports = list_ports.comports()
    if not ports:
        if show:
            print("No serial ports found.")
        return []
    
    if show:
        print("Available serial ports:")
        for port in ports:
            print(f" - {port.device}: {port.description}")
    return [port.device for port in ports]


# -----------------------------------------------
def main(port): #Currently using common baudrate 19200
# -----------------------------------------------
    # print(f"Select you serial port.")
    # print("Type the whole name in ()\nFor example: -COM10: Prolific USB-to-Serial Comm Port (COM10) \nyou would type 'com10'")

    # while(True): #select port in this loop
    #     New_ports = list_available_ports()
    #     if not New_ports:
    #         input("Insert your adapter and click 'Enter' to refresh the list")
    #         continue                    
    #     port = str(input('Port: ')).upper()
    #     if not port in New_ports:
    #         print(f"Port: {port} not valid, plese try again")
    #         continue
    #     else:
    #         print(f"Connecting to Port: {port} at baud rate 19200")
    #         break

    #Port selected, now trying to open serial port
    try:
        MB_Port = serial.Serial(port = port,
                                baudrate= 19200, #baudrate of 19200
                                bytesize= serial.EIGHTBITS,
                                parity= serial.PARITY_NONE,
                                stopbits= serial.STOPBITS_ONE, 
                                timeout=0
                                )
    except serial.SerialException as e:
        print(f"Serial port error: {e}")
    except KeyboardInterrupt:
        print("\nOperation cancelled by user.")
    finally:
        if 'MB_Port' in locals() and MB_Port.is_open:
            print(f"Successfully connected to {MB_Port.name} at 19200 baudrate")
    
    #---------------------------------------------------------
    #Connected to serial port and hopefully manta. Now time to send ModBus request
    durToWait = 1.5
    durBetween = 0.05
    loopDur = 1
    while(True): #Main loop
        loop_time = time.time()
        while(True): #Loop to wait for manta to respond
            loop_time = loop_time + loopDur/2
            (err, dev, addr, cnt, data) = modbusRd(MB_Port, devAddr=1, memAddr=0, numRegs=2, timeout=durToWait)
            if err == 0:
                break
            print(f".", end="", flush=True)
            while(time.time() < loop_time):
                time.sleep(50/1000)   # do nothing
        
        print(f"", flush=True)

        header = ["Date time"] + Params
        if Human:
            print('\t'.join(header))
        else:
            print(','.join(header))
        # print(f"Data time", end = '\t' )
        # for x in Params:
        #     print(x, end='\t')

        # print("", flush=True)

        loop_time = time.time()
        while(True):
            # print("while")
            # print('\n', end='')/
            current = 4
            loop_time = loop_time + loopDur
            # (err, dev, addr, cnt, data) = modbusRd(MB_Port, devAddr=1, memAddr=60, numRegs=2, timeout=durToWait)
            # if err == 0:
            #     print(data)
            # else:
            #     print(f"Error: {err}")
            (err, dev, addr, cnt, data) = modbusRd(MB_Port, devAddr=1, memAddr=0, numRegs=(len(Params)*2), timeout=durToWait)
            if err == 0:
                raw_data = bytes.fromhex(data) 
                for index, key in enumerate(table):
                    # print(f'current: {current}')
                    table[key] = struct.unpack('!f', raw_data[(current - 4):current])[0]
                    current += 4
                # Decoded = struct.unpack('!f', raw_data[0:4])[0]
                # Decoded2 = struct.unpack('!f', raw_data[4:8])[0]
                # Decoded3 = struct.unpack('!f', raw_data[8:12])[0]
                if not Debug:
                    timestamp = datetime.now().strftime("%m/%d/%Y %H:%M:%S")
                    row = [timestamp] + [f"{table[x]:.3f}" for x in table]
                    if Human:
                        print('\t'.join(row))
                    else:
                        print(','.join(row))
                if Debug:
                    print(f"{datetime.now().strftime("%m/%d/%Y %H:%M:%S")}", end='\t') # | Data: {Decoded} | Data2: {Decoded2} | pH: {Decoded3}")
                    print(f'device: {dev} | address: {addr} | count: {cnt} | data in hex: {data}', end=' | ')                
                    for x in table:
                        print(f'{x}: {table[x]}', end='\t')
                    print('', flush=True)   
                # else:
                #     for x in table:
                #         print(f'{table[x]:0.3f}', end='\t', flush=True)
    
            while(time.time() < loop_time):
                time.sleep(50/1000)   # do nothing
    

if __name__ == "__main__":
    print(f"Manta ModBus Tool\nYou provided {len(sys.argv)} arguments\n")

    if len(sys.argv) < 2:
        print('Usage: python MantaModb.py <port>')
        print("Example: python AlphaFluorometerTool.py COM3 5           communicate on port COM3 at 19200")
        print("         python AlphaFluorometerTool.py /dev/ttyUSB0 5   communicate on port /dev/ttyUSB0 at 19200\n")
        list_available_ports(True) #True means I want it to print out the ports available
        sys.exit(1)

    new_ports = list_available_ports(False)
    if not new_ports:
        print("No ports available, install you adapter and try again")
        sys.exit(1)

    selected_port = str(sys.argv[1]).upper()
    
    if not selected_port in new_ports:
        print(f"Port: {selected_port} not valid, plese try again")
        sys.exit(1)


    main(selected_port)

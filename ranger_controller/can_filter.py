#!/usr/bin/env python3
"""
CAN过滤器 - 只保留指定ID的CAN帧
保留: 0x221, 0x271, 0x281, 0x311, 0x321
"""

import socket
import struct
import time

# CAN IDs to keep
ALLOWED_IDS = {0x221, 0x271, 0x281, 0x311, 0x321}

def parse_can_frame(data):
    """解析CAN帧"""
    # CAN frame structure (socketcan):
    # struct can_frame {
    #     canid_t can_id;  /* 32 bit */
    #     __u8 len;         /* frame payload length */
    #     __u8 __pad;       /* padding */
    #     __u8 __res0;      /* reserved / extended msg */
    #     __u8 __res1;      /* reserved / extended msg */
    #     __u8 data[8];    /* 8 bytes data */
    # }
    can_id = struct.unpack_from('<I', data, 0)[0]
    can_id &= 0x1FFFFFFF  # 29-bit effective ID
    dlc = data[4]
    payload = data[8:8+dlc]
    return can_id, payload

def main():
    # 打开原始套接字
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind(('can0',))  # CAN接口名称
    
    print(f"开始过滤CAN数据，保留ID: {[hex(x) for x in sorted(ALLOWED_IDS)]}")
    print("按 Ctrl+C 退出\n")
    
    try:
        while True:
            frame, addr = sock.recvfrom(72)  # CAN帧最大72字节
            can_id, payload = parse_can_frame(frame)
            
            if can_id in ALLOWED_IDS:
                data_hex = ' '.join(f'{b:02x}' for b in payload)
                print(f"ID: {hex(can_id)} ({can_id}) 数据: {data_hex}")
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        sock.close()

if __name__ == '__main__':
    main()
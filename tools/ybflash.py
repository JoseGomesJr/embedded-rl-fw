#!/usr/bin/env python3
"""Grava/lê a STM32F103 da placa Yahboom YB-EST01 pela USB (CH340), via bootloader UART da ST (AN3155).

O circuito de "one-key download" da placa liga as linhas do CH340 assim (medido em 07/12/2026;
bootloader: RTS sobe ANTES do DTR, depois o RTS cai):
  RTS ativo  -> NRST baixo (segura o reset)
  DTR ativo  -> BOOT0 alto (bootloader no próximo reset)
O stm32flash -i não entra no bootloader de forma confiável nesta placa; por isso este script.

  python ybflash.py write build/stm32_balance/zephyr/zephyr.bin   # apaga as páginas, grava, confere, roda
  python ybflash.py read dump.bin [--size 262144]                 # lê a flash (só leitura)
  python ybflash.py reset                                         # reinicia na aplicação
"""
import argparse
import sys
import time

import serial

FLASH = 0x08000000
PAGE = 2048  # F103 alta densidade
ACK, NACK = 0x79, 0x1F


def reset(s, bootloader):
    # A ordem importa (testado 3/3 x 0/3): o RTS tem de subir ANTES do DTR. Com o DTR primeiro,
    # o chip nunca entra no bootloader.
    s.rts = True        # reset
    time.sleep(0.1)
    s.dtr = bootloader  # BOOT0
    time.sleep(0.1)
    s.rts = False
    time.sleep(0.1)
    s.dtr = False


def ack(s, what):
    r = s.read(1)
    if r != bytes([ACK]):
        sys.exit(f"{what}: esperava ACK, veio {r.hex() or 'nada'}")


def cmd(s, c):
    s.write(bytes([c, c ^ 0xFF]))
    ack(s, f"comando 0x{c:02X}")


def addr(s, a):
    b = a.to_bytes(4, "big")
    s.write(b + bytes([b[0] ^ b[1] ^ b[2] ^ b[3]]))
    ack(s, f"endereço 0x{a:08X}")


def xor(data):
    x = 0
    for v in data:
        x ^= v
    return x


def enter(port):
    s = serial.Serial()
    s.port, s.baudrate, s.parity, s.timeout = port, 57600, serial.PARITY_EVEN, 1
    s.dtr = s.rts = False
    s.open()
    for _ in range(5):
        time.sleep(0.2)
        reset(s, bootloader=True)
        s.reset_input_buffer()
        s.write(b"\x7f")
        if s.read(1) == bytes([ACK]):
            return s
    sys.exit("o bootloader não respondeu (robô ligado? porta certa?)")


def read_mem(s, a, n):
    out = bytearray()
    while n:
        k = min(n, 256)
        cmd(s, 0x11)
        addr(s, a)
        s.write(bytes([k - 1, (k - 1) ^ 0xFF]))
        ack(s, "tamanho da leitura")
        chunk = s.read(k)
        if len(chunk) != k:
            sys.exit(f"leitura curta em 0x{a:08X}")
        out += chunk
        a, n = a + k, n - k
    return bytes(out)


def write(s, data):
    data += b"\xff" * (-len(data) % 4)
    pages = (len(data) + PAGE - 1) // PAGE
    cmd(s, 0x43)  # erase (bootloader v2.2 da F1 não tem o 0x44)
    lst = bytes([pages - 1]) + bytes(range(pages))
    s.timeout = 20
    s.write(lst + bytes([xor(lst)]))
    ack(s, f"apagar {pages} páginas")
    s.timeout = 1
    for off in range(0, len(data), 256):
        chunk = data[off:off + 256]
        cmd(s, 0x31)
        addr(s, FLASH + off)
        s.write(bytes([len(chunk) - 1]) + chunk + bytes([(len(chunk) - 1) ^ xor(chunk)]))
        ack(s, f"gravar 0x{FLASH + off:08X}")
    if read_mem(s, FLASH, len(data)) != data:
        sys.exit("VERIFICAÇÃO FALHOU: a flash não bate com o arquivo")
    print(f"gravados e conferidos {len(data)} bytes ({pages} páginas)")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("op", choices=["write", "read", "reset"])
    p.add_argument("file", nargs="?")
    p.add_argument("--size", type=int, default=256 * 1024)
    p.add_argument("--port", default="/dev/ttyUSB0")
    a = p.parse_args()

    if a.op == "reset":
        s = serial.Serial()
        s.port = a.port
        s.dtr = s.rts = False
        s.open()
    else:
        if not a.file:
            p.error("falta o arquivo")
        s = enter(a.port)
        if a.op == "write":
            write(s, open(a.file, "rb").read())
        else:
            open(a.file, "wb").write(read_mem(s, FLASH, a.size))
            print(f"lidos {a.size} bytes -> {a.file}")
    reset(s, bootloader=False)
    s.close()


if __name__ == "__main__":
    main()

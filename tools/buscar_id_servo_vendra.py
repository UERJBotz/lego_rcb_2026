from machine import Pin, UART

from lib.servo_vendra import ServoVendra

uart = UART(
    1,
    baudrate=ServoVendra.BAUD_RATE,
    bits=8,
    parity=None,
    stop=1,
    tx=Pin(17),
    rx=Pin(18),
    timeout=1,
    timeout_char=1,
)

try:
    print("Buscando servos Vendra nos IDs 0-253...")

    def mostrar_progresso(verificados):
        print("IDs verificados: {}/254".format(verificados))

    servos = ServoVendra.buscar_servos(uart, progresso=mostrar_progresso)
    if servos:
        for servo in servos:
            print("Servo encontrado: ID={}, posição={}".format(
                servo["id"], servo["posicao"]
            ))
    else:
        print("Nenhum servo respondeu.")
finally:
    uart.deinit()

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

# Tabla de decodificación de 7 segmentos activos en bajo {a,b,c,d,e,f,g}
SEG_MAP = {
    0b0000001: "0",
    0b1001111: "1",
    0b0010010: "2",
    0b0000110: "3",
    0b1001100: "4",
    0b0100100: "5",
    0b0100000: "6",
    0b0001111: "7",
    0b0000000: "8",
    0b0000100: "9",
    0b1111110: "-",
    0b1111111: " ",
}

SEQ_ADELANTE = [(1, 0), (1, 1), (0, 1), (0, 0)]
SEQ_ATRAS    = [(0, 1), (1, 1), (1, 0), (0, 0)]


def set_uio_inputs(dut, enc_a, enc_b, modo):
    """Empaqueta modo (bit 2), enc_b (bit 1) y enc_a (bit 0) en uio_in."""
    dut.uio_in.value = ((modo & 1) << 2) | ((enc_b & 1) << 1) | (enc_a & 1)


def leer_anodos_y_seg(dut):
    uo_val = int(dut.uo_out.value)
    uio_val = int(dut.uio_out.value)
    seg_val = uo_val & 0x7F
    an0 = (uo_val >> 7) & 1
    an5_1 = (uio_val >> 3) & 0x1F
    an_val = (an5_1 << 1) | an0
    return an_val, seg_val


async def aplicar_reset(dut, estado):
    """Reinicia el chip (rst_n = 0) y deja el encoder en reposo."""
    await Timer(1, units="ns")
    dut.ena.value = 1
    dut.rst_n.value = 0
    estado["enc_a"] = 0
    estado["enc_b"] = 0
    estado["idx"] = 0
    set_uio_inputs(dut, 0, 0, estado["modo"])
    await ClockCycles(dut.clk, 5)
    await Timer(1, units="ns")
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def mover_encoder(dut, estado, flancos, dir_adelante, ciclos_por_flanco):
    """Genera N flancos en cuadratura 4X a través de uio_in[1:0]."""
    secuencia = SEQ_ADELANTE if dir_adelante else SEQ_ATRAS
    for _ in range(flancos):
        await Timer(1, units="ns")
        a, b = secuencia[estado["idx"]]
        estado["enc_a"] = a
        estado["enc_b"] = b
        set_uio_inputs(dut, a, b, estado["modo"])
        estado["idx"] = (estado["idx"] + 1) % 4
        await ClockCycles(dut.clk, ciclos_por_flanco)
    await ClockCycles(dut.clk, 5)


async def verificar_pantalla(dut, etiqueta, esperado):
    """Captura los 6 dígitos detectando automáticamente cada cambio de ánodo."""
    pantalla = ["?"] * 6
    # Espera estabilización del divisor compartido (22 ciclos) + BCD (17 ciclos)
    await ClockCycles(dut.clk, 120)

    vistos = set()
    an_anterior = None
    max_ciclos = 60000  # Suficiente tanto para CICLOS_DIGITO=4 como para 9000

    for _ in range(max_ciclos):
        await Timer(1, units="ns")
        an_val, seg_val = leer_anodos_y_seg(dut)
        if an_val != an_anterior:
            an_anterior = an_val
            for b in range(6):
                if ((an_val >> b) & 1) == 0:
                    pantalla[b] = SEG_MAP.get(seg_val, "?")
                    vistos.add(b)
            if len(vistos) == 6:
                break
        await ClockCycles(dut.clk, 1)

    lectura = "".join(pantalla[5 - i] for i in range(6))
    dut._log.info(f"{etiqueta} -> [{lectura}]")
    assert lectura == esperado, f"Fallo en '{etiqueta}': se leyó [{lectura}], se esperaba [{esperado}]"


@cocotb.test()
async def test_project(dut):
    """Suite de 15 pruebas integrales para el controlador de motor en Tiny Tapeout."""
    cocotb.start_soon(Clock(dut.clk, 100, units="ns").start())

    # Detectar si CICLOS_VENTANA fue acelerado (4000) o está en valor por defecto
    ventana = 4000
    try:
        v_read = int(dut.user_project.u_motor_top.CICLOS_VENTANA.value)
        if v_read > 0:
            ventana = v_read
    except Exception:
        pass

    dut._log.info(f"CICLOS_VENTANA detectado = {ventana}")

    estado = {"idx": 0, "enc_a": 0, "enc_b": 0, "modo": 1}
    dut.ui_in.value = 100  # PPR = 100 (400 flancos/vuelta)
    await aplicar_reset(dut, estado)

    # --- BLOQUE 1: POSICIÓN ANGULAR POSITIVA ---
    await verificar_pantalla(dut, "01. Reposo tras reset (0°)               ", " 00000")

    await mover_encoder(dut, estado, 100, True, 4)
    await verificar_pantalla(dut, "02. Avance +100 flancos (+90°)           ", " 00090")

    await mover_encoder(dut, estado, 299, True, 4)
    await verificar_pantalla(dut, "03. Limite +399 flancos (+359°)          ", " 00359")

    await mover_encoder(dut, estado, 1, True, 4)
    await verificar_pantalla(dut, "04. Vuelta completa +400 flancos (0°)    ", " 00000")

    await mover_encoder(dut, estado, 550, True, 2)
    await verificar_pantalla(dut, "05. Multiples vueltas +950 flancos (+135)", " 00135")

    # --- BLOQUE 2: INMUNIDAD A RUIDO EN EL ENCODER ---
    await Timer(1, units="ns")
    set_uio_inputs(dut, 1, 1, estado["modo"])
    await ClockCycles(dut.clk, 5)
    await Timer(1, units="ns")
    set_uio_inputs(dut, 0, 0, estado["modo"])
    await ClockCycles(dut.clk, 5)
    await verificar_pantalla(dut, "06. Ruido 00->11->00 ignorado (+135°)    ", " 00135")

    # --- BLOQUE 3: VELOCIDAD EN RPM (MODO = 0) ---
    estado["modo"] = 0
    await aplicar_reset(dut, estado)
    await mover_encoder(dut, estado, 400, True, 4)
    await ClockCycles(dut.clk, max(60, ventana - 1605 + 60))
    await verificar_pantalla(dut, "07. Velocidad baja (400 flancos = 60 RPM)", " 00060")

    await aplicar_reset(dut, estado)
    await mover_encoder(dut, estado, 1600, True, 2)
    await ClockCycles(dut.clk, max(60, ventana - 3205 + 60))
    await verificar_pantalla(dut, "08. Velocidad alta (1600 flanc = 240 RPM)", " 00240")

    await ClockCycles(dut.clk, ventana + 60)
    await verificar_pantalla(dut, "09. Motor detenido tras frenado (0 RPM)  ", " 00000")

    # --- BLOQUE 4: ÁNGULOS NEGATIVOS Y FILTRO ANTI '-0' ---
    estado["modo"] = 1
    await aplicar_reset(dut, estado)

    await mover_encoder(dut, estado, 1, False, 4)
    await verificar_pantalla(dut, "10. Reversa -1 flanco (0° sin signo '-') ", " 00000")

    await mover_encoder(dut, estado, 99, False, 4)
    await verificar_pantalla(dut, "11. Reversa -100 flancos (-90°)          ", "-00090")

    await mover_encoder(dut, estado, 299, False, 4)
    await verificar_pantalla(dut, "12. Reversa limite -399 flancos (-359°)  ", "-00359")

    await mover_encoder(dut, estado, 1, False, 4)
    await verificar_pantalla(dut, "13. Reversa vuelta exacta -400 (0°)      ", " 00000")

    # --- BLOQUE 5: CAMBIO DE PPR (200) Y PROTECCIÓN PPR = 0 ---
    await aplicar_reset(dut, estado)
    dut.ui_in.value = 200
    await mover_encoder(dut, estado, 100, True, 2)
    await verificar_pantalla(dut, "14. Cambio PPR=200, +100 flancos (+45°)  ", " 00045")

    dut.ui_in.value = 0
    await verificar_pantalla(dut, "15. Proteccion PPR=0 (0° seguro)         ", " 00000")

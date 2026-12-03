"""Controller section of the base board: netlist, parts (LCSC) and placement.

Circuit
  12 V in (XT30) -> P-MOSFET reverse-polarity switch (Q1, gate clamp DZ1)
  -> +12V (bottom copper pour, feeds the nine servo connectors) with TVS D1
  and bulk capacitors C1, C2.
  Buck TPS563201 (U1) 3.3 V, input from +12V or USB VBUS through the
  Schottky OR (D2, D3), so the ESP32 can be flashed from USB alone while the
  servos stay unpowered.
  ESP32-S3-WROOM-1-N8R2 (U2), native USB on IO19/IO20 with ESD (U5).
  Half-duplex servo bus: U3 (74LVC1G125, enabled by BUS_DIR low) drives the
  line, U4 (always enabled) reads it back; 10k pull-up, 100R series to the
  connectors.
  VSENSE divider 33k/10k on IO1, status LED on IO41, EN and BOOT buttons.

Pin assignments come from the KiCad symbols (RF_Module:ESP32-S3-WROOM-1,
Regulator_Switching:TPS562200 family, Power_Protection:USBLC6-2SC6,
74xGxx:74LVC1G125).  LCSC codes were checked against the JLCPCB catalogue.
"""

# ref: (lib, footprint, value, lcsc, (x, y) local mm, rotation deg, {pad: net})
PARTS = {
    # ---------------------------------------------------------------- power in
    'J1': ('Connector_AMASS', 'AMASS_XT30PW-M_1x02_P2.50mm_Horizontal', 'XT30PW-M', 'C431092',
           (38.0, -13.5), 0, {'1': 'GND', '2': 'VIN_RAW'}),
    'Q1': ('Package_SO', 'SOIC-8_3.9x4.9mm_P1.27mm', 'AO4407A', 'C16072',
           (27.0, -22.0), 90, {'1': '+12V', '2': '+12V', '3': '+12V', '4': 'Q1_G',
                               '5': 'VIN_RAW', '6': 'VIN_RAW', '7': 'VIN_RAW', '8': 'VIN_RAW'}),
    'DZ1': ('Diode_SMD', 'D_SOD-123', 'BZT52C12', 'C43491', (21.0, -21.0), 90,
            {'1': '+12V', '2': 'Q1_G'}),
    'R1': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (21.0, -26.0), 90,
           {'1': 'Q1_G', '2': 'GND'}),
    'D1': ('Diode_SMD', 'D_SMB', 'SMBJ15A', 'C113988', (26.5, -31.0), 0,
           {'1': '+12V', '2': 'GND'}),
    'C1': ('Capacitor_SMD', 'CP_Elec_10x10', '470uF 25V', 'C2915650', (37.5, -28.5), 0,
           {'1': '+12V', '2': 'GND'}),
    'C2': ('Capacitor_SMD', 'CP_Elec_10x10', '470uF 25V', 'C2915650', (37.5, -41.0), 0,
           {'1': '+12V', '2': 'GND'}),
    # ------------------------------------------------------------- 3.3 V buck
    'D2': ('Diode_SMD', 'D_SMA', 'SS34', 'C8678', (-22.0, -26.0), 90, {'1': 'VBUCK', '2': 'VBUS'}),
    'D3': ('Diode_SMD', 'D_SMA', 'SS34', 'C8678', (-16.0, -26.0), 90, {'1': 'VBUCK', '2': '+12V'}),
    'U1': ('Package_TO_SOT_SMD', 'SOT-23-6', 'TPS563201DDCR', 'C116592', (-14.0, -37.0), 0,
           {'1': 'GND', '2': 'SW', '3': 'VBUCK', '4': 'FB', '5': 'VBUCK_EN', '6': 'VBST'}),
    'C3': ('Capacitor_SMD', 'C_0805_2012Metric', '10uF 25V', 'C15850', (-19.5, -35.5), 90,
           {'1': 'VBUCK', '2': 'GND'}),
    'C4': ('Capacitor_SMD', 'C_0603_1608Metric', '100nF', 'C14663', (-19.5, -40.0), 90,
           {'1': 'VBUCK', '2': 'GND'}),
    'R2': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (-19.5, -31.0), 90,
           {'1': 'VBUCK', '2': 'VBUCK_EN'}),
    'C5': ('Capacitor_SMD', 'C_0603_1608Metric', '100nF', 'C14663', (-10.5, -33.0), 0,
           {'1': 'VBST', '2': 'SW'}),
    'L1': ('Inductor_SMD', 'L_Sunlord_SWPA4030S', '3.3uH', 'C15269', (-7.0, -37.0), 0,
           {'1': 'SW', '2': '+3V3'}),
    'R3': ('Resistor_SMD', 'R_0603_1608Metric', '33k', 'C4216', (-14.0, -42.0), 0,
           {'1': '+3V3', '2': 'FB'}),
    'R4': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (-14.0, -44.5), 0,
           {'1': 'FB', '2': 'GND'}),
    'C6': ('Capacitor_SMD', 'C_0805_2012Metric', '22uF 25V', 'C45783', (-7.0, -42.5), 0,
           {'1': '+3V3', '2': 'GND'}),
    'C7': ('Capacitor_SMD', 'C_0805_2012Metric', '22uF 25V', 'C45783', (-7.0, -45.5), 0,
           {'1': '+3V3', '2': 'GND'}),
    # ------------------------------------------------------------------ ESP32
    'U2': ('RF_Module', 'ESP32-S3-WROOM-1', 'ESP32-S3-WROOM-1-N8R2', 'C2913204', (0.0, -14.0), 0, {
        '1': 'GND', '2': '+3V3', '3': 'EN', '13': 'USB_DN', '14': 'USB_DP',
        '27': 'BOOT', '31': 'BUS_TX', '32': 'BUS_RX', '33': 'BUS_DIR', '34': 'LED',
        '39': 'VSENSE', '40': 'GND', '41': 'GND'}),
    'C8': ('Capacitor_SMD', 'C_0805_2012Metric', '22uF 25V', 'C45783', (-12.5, -9.5), 90,
           {'1': '+3V3', '2': 'GND'}),
    'C9': ('Capacitor_SMD', 'C_0603_1608Metric', '100nF', 'C14663', (-12.5, -13.5), 90,
           {'1': '+3V3', '2': 'GND'}),
    'R5': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (-12.5, -17.5), 90,
           {'1': '+3V3', '2': 'EN'}),
    'C10': ('Capacitor_SMD', 'C_0603_1608Metric', '1uF', 'C15849', (-12.5, -21.0), 90,
            {'1': 'EN', '2': 'GND'}),
    'SW1': ('Button_Switch_SMD', 'SW_Push_1P1T_XKB_TS-1187A', 'RESET', 'C318884', (-24.0, -45.0), 0,
            {'1': 'EN', '2': 'GND'}),
    'SW2': ('Button_Switch_SMD', 'SW_Push_1P1T_XKB_TS-1187A', 'BOOT', 'C318884', (13.0, -46.0), 0,
            {'1': 'BOOT', '2': 'GND'}),
    'R6': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (12.5, -26.5), 90,
           {'1': '+3V3', '2': 'BOOT'}),
    'R7': ('Resistor_SMD', 'R_0603_1608Metric', '1k', 'C21190', (2.0, -31.0), 0,
           {'1': 'LED', '2': 'LED_A'}),
    'LED1': ('LED_SMD', 'LED_0603_1608Metric', 'RED', 'C2286', (2.0, -33.5), 180,
             {'1': 'GND', '2': 'LED_A'}),
    'R8': ('Resistor_SMD', 'R_0603_1608Metric', '33k', 'C4216', (-2.5, -31.0), 0,
           {'1': '+12V', '2': 'VSENSE'}),
    'R9': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (-2.5, -33.5), 0,
           {'1': 'VSENSE', '2': 'GND'}),
    # -------------------------------------------------------------------- USB
    'J2': ('Connector_USB', 'USB_C_Receptacle_HRO_TYPE-C-31-M-12', 'USB-C', 'C165948', (-29.5, -4.0), 180, {
        'A1': 'GND', 'B12': 'GND', 'A12': 'GND', 'B1': 'GND',
        'A4': 'VBUS', 'B9': 'VBUS', 'A9': 'VBUS', 'B4': 'VBUS',
        'A5': 'CC1', 'B5': 'CC2', 'A6': 'USB_DP', 'B6': 'USB_DP', 'A7': 'USB_DN', 'B7': 'USB_DN',
        'S1': 'GND'}),
    'U5': ('Package_TO_SOT_SMD', 'SOT-23-6', 'USBLC6-2SC6', 'C7519', (-26.0, -14.0), 0,
           {'1': 'USB_DN', '6': 'USB_DN', '3': 'USB_DP', '4': 'USB_DP', '5': 'VBUS', '2': 'GND'}),
    'R10': ('Resistor_SMD', 'R_0603_1608Metric', '5.1k', 'C23186', (-33.5, -12.0), 90,
            {'1': 'CC1', '2': 'GND'}),
    'R11': ('Resistor_SMD', 'R_0603_1608Metric', '5.1k', 'C23186', (-21.0, -12.0), 90,
            {'1': 'CC2', '2': 'GND'}),
    # -------------------------------------------------------------- servo bus
    'U3': ('Package_TO_SOT_SMD', 'SOT-23-5', '74LVC1G125', 'C23654', (14.0, -34.0), 0,
           {'1': 'BUS_DIR', '2': 'BUS_TX', '3': 'GND', '4': 'BUS_INT', '5': '+3V3'}),
    'U4': ('Package_TO_SOT_SMD', 'SOT-23-5', '74LVC1G125', 'C23654', (14.0, -40.0), 0,
           {'1': 'GND', '2': 'BUS_INT', '3': 'GND', '4': 'BUS_RX', '5': '+3V3'}),
    'C11': ('Capacitor_SMD', 'C_0603_1608Metric', '100nF', 'C14663', (19.5, -34.0), 90,
            {'1': '+3V3', '2': 'GND'}),
    'C12': ('Capacitor_SMD', 'C_0603_1608Metric', '100nF', 'C14663', (19.5, -40.0), 90,
            {'1': '+3V3', '2': 'GND'}),
    'R12': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (8.5, -37.0), 90,
            {'1': '+3V3', '2': 'BUS_DIR'}),
    'R13': ('Resistor_SMD', 'R_0603_1608Metric', '10k', 'C25804', (19.5, -45.0), 0,
            {'1': '+3V3', '2': 'BUS_INT'}),
    'R14': ('Resistor_SMD', 'R_0603_1608Metric', '100', 'C22775', (24.5, -45.0), 0,
            {'1': 'BUS_INT', '2': 'SERVO_SIG'}),
}

# cluster region (local mm): x0, y0, x1, y1 ; y = 0 is the flat board edge
REGION = (-37.0, -50.0, 48.0, 0.0)
# ESP32 antenna keep-out (both layers), local
ANTENNA_KEEPOUT = [(-10.0, -7.8), (10.0, -7.8), (10.0, 3.0), (-10.0, 3.0)]

# routing classes: net -> (track width, clearance)
NET_CLASS = {
    'VIN_RAW': (0.6, 0.3), '+12V': (0.6, 0.3), 'GND': (0.4, 0.2),
    'VBUCK': (0.5, 0.2), 'SW': (0.5, 0.2), '+3V3': (0.4, 0.2), 'VBUS': (0.4, 0.15),
    'USB_DP': (0.2, 0.15), 'USB_DN': (0.2, 0.15), 'CC1': (0.2, 0.15), 'CC2': (0.2, 0.15),
}
DEFAULT_CLASS = (0.25, 0.2)
ROUTE_ORDER = ['Q1_G', '+12V', 'SW', 'VBUCK', 'VBST', 'FB', 'VBUCK_EN', '+3V3',
               'USB_DP', 'USB_DN', 'CC1', 'CC2', 'VBUS', 'GND', 'EN', 'BOOT', 'BUS_TX', 'BUS_RX', 'BUS_DIR',
               'BUS_INT', 'LED', 'LED_A', 'VSENSE', 'SERVO_SIG']

# copper zones on F.Cu for the servo current path (pads "REF:PAD"), filled
# before the GND pour; +12V is also stitched to the bottom +12V pour
POWER_ZONES = {
    'VIN_RAW': ['J1:2', 'Q1:5', 'Q1:6', 'Q1:7', 'Q1:8'],
    '+12V': ['Q1:1', 'Q1:2', 'Q1:3', 'D1:1', 'C1:1', 'C2:1'],
}

with open('../drv8323-breakout/MCU.kicad_sch', 'r', encoding='utf-8', errors='ignore') as f:
    text = f.read()

sym_text = text[text.find('(symbol "RF_Module:ESP32-S3-WROOM-2"'):]
sym_text = sym_text[:sym_text.find('(symbol "Connector:Conn_01x01_Pin"')]

for block in sym_text.split('(pin '):
    if not block.strip(): continue
    name, num, at = '', '', ''
    for line in block.splitlines():
        if '(name ' in line:
            name = line.split('"')[1]
        if '(number ' in line:
            num = line.split('"')[1]
        if '(at ' in line and not at:
            at = line.strip()
    if name:
        parts = at.replace('(', '').replace(')', '').split()
        if len(parts) >= 3:
            try:
                y = float(parts[2])
                sch_y = 95.25 - y
                print(f"Pin {num:>2}: {name:<10} | Lib (at {parts[1]:>5}, {parts[2]:>5}) | Sch Y: {sch_y:6.2f}")
            except:
                print(f"Pin {num:>2}: {name:<10} | {at}")

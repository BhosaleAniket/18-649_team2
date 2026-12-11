$py = 'import spidev,time; s=spidev.SpiDev(); s.open(0,1); s.max_speed_hz=500000; s.xfer2([0xC0]); time.sleep(0.05); print([hex(b) for b in s.xfer2([0x03,0x0E,0x00])])'
$remote = "python3 -c '$py'"
ssh team2@172.26.51.122 $remote

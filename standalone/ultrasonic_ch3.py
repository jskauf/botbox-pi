import time
from smbus2 import SMBus, i2c_msg

BUS = 3
MUX_ADDRESS = 0x70
MUX_CHANNEL = 4
SENSOR_ADDRESS = 0x57

try:
    with SMBus(BUS) as bus:
        # Select mux channel 3 (the mux's fourth port).
        bus.write_byte(MUX_ADDRESS, 1 << MUX_CHANNEL)
        time.sleep(0.05)

        print("Reading sensor on mux channel 3. Press Ctrl+C to stop.")

        while True:
            bus.i2c_rdwr(i2c_msg.write(SENSOR_ADDRESS, [0x01]))
            time.sleep(0.12)

            response = i2c_msg.read(SENSOR_ADDRESS, 3)
            bus.i2c_rdwr(response)

            data = list(response)
            raw = (data[0] << 16) | (data[1] << 8) | data[2]
            distance_mm = raw / 1000

            print(
                f"{distance_mm:.1f} mm ({distance_mm / 10:.2f} cm)",
                flush=True,
            )
            time.sleep(0.5)

except KeyboardInterrupt:
    print("\nStopped.")
except OSError as error:
    print(f"I2C error: {error}")
    print("Check bus 3, mux address 0x70, and sensor address 0x57 on channel 3.")

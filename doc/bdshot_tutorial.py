from bdshot import *

# Example 1: Pack from throttle and telemetry request
value = pack_bdshot_value(throttle=1000, telemetry_request=True)
print_bdshot_12bit(value, "Example 1: Throttle 1000 + Telemetry")

print("\n" + "="*50 + "\n")

# Example 2: From raw 12-bit value
raw_12bit = 0b10000011000  # = 1048 decimal, telemetry=1, throttle=1048 & 2047 = 40
print_bdshot_12bit(raw_12bit, "Example 2: Raw 12-bit input")

print("\n" + "="*50 + "\n")

# Example 3: Zero throttle, no telemetry
value = pack_bdshot_value(0, False)
print_bdshot_12bit(value, "Example 3: Zero throttle")

print("\n" + "="*50 + "\n")
# Example 3: Zero throttle, no telemetry
value = pack_bdshot_value(1046, False)
print_bdshot_12bit(value, "Example 3: 1046 throttle")

print("\n" + "="*50 + "\n")
# Example 3: 2047 throttle, no telemetry
value = pack_bdshot_value(2047, False)
print_bdshot_12bit(value, "Example 3: 2047 throttle 0 telemetery")

print("\n" + "="*50 + "\n")
# Example 3: 2047 throttle, with telemetry
value = pack_bdshot_value(2047, True)
print_bdshot_12bit(value, "Example 3: 2047 throttle with telemetery")

print("\n" + "="*50 + "\n")
print("\n" + "="*50 + "\n")
print("\n" + "="*50 + "\n")
frame = prepare_bdshot_package(0)
print(f"Binary: {frame:016b}")
print_bdshot_decode(frame)

print("\n" + "="*50 + "\n")

frame = prepare_bdshot_package(140)
print(f"Binary: {frame:016b}")
print_bdshot_decode(frame)

print("\n" + "="*50 + "\n")

frame = prepare_bdshot_package(2047)
print(f"Binary: {frame:016b}")
print_bdshot_decode(frame)

print("\n" + "="*50 + "\n")

frame = prepare_bdshot_package(1953)
print(f"Binary: {frame:016b}")
print_bdshot_decode(frame)

print("\n" + "="*50 + "\n")
print(1046)
f = 0b100000101100
print(f"{f:012b}")
frame = prepare_bdshot_package(1046)
print(f"Binary: {frame:016b}")
print_bdshot_decode(frame)

print("\n" + "="*50 + "\n")


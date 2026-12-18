"""统一发现接口验证，运行 python -X utf8 tests/test_discover_devices.py DLL路径。"""
import ctypes as c
import sys

class Options(c.Structure):
    _fields_ = [("struct_size", c.c_uint32), ("transports", c.c_uint32),
                ("timeout_ms", c.c_int32), ("serial_timeout_ms", c.c_int32), ("local_ip", c.c_char * 64)]

class Device(c.Structure):
    _fields_ = [("transport", c.c_uint32), ("type", c.c_int32), ("serial_number", c.c_char * 64),
                ("model", c.c_char * 64), ("address", c.c_char * 128), ("local_ip", c.c_char * 64),
                ("port", c.c_int32), ("baud_rate", c.c_int32), ("usb_bus", c.c_int32), ("usb_address", c.c_int32)]

sdk = c.CDLL(sys.argv[1])
discover = sdk.terra_discover_devices
discover.argtypes = [c.POINTER(Options), c.POINTER(Device), c.c_int, c.POINTER(c.c_int)]
discover.restype = c.c_int
options = Options(c.sizeof(Options), 7, 1000, 300)
count = c.c_int(99)
assert discover(None, None, 1, c.byref(count)) == -2
assert count.value == 0
invalid = Options(1, 7, 1000, 300)
assert discover(c.byref(invalid), None, 0, c.byref(count)) == -2
options.transports = 8
assert discover(c.byref(options), None, 0, c.byref(count)) == -2
options.transports = 7
devices = (Device * 256)()
status = discover(c.byref(options), devices, len(devices), c.byref(count))
print("status=", status, "count=", count.value)
assert status == 0
for device in devices[:min(count.value, len(devices))]:
    print(device.transport, device.serial_number.decode(), device.model.decode(),
          device.address.decode(), device.local_ip.decode(), device.port, device.baud_rate)
print("PASS")

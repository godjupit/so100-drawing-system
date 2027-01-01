"""Read-only scan: ping IDs, print status. Does NOT move anything."""
import sys
from sts import STSBus

port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
bus = STSBus(port)
found = [i for i in range(1, 11) if bus.ping(i)]
print("found ids:", found)
for i in found:
    try:
        print(i, bus.status(i))
    except IOError as e:
        print(i, "ERR", e)
bus.close()

export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
export PKG_CONFIG_PATH=/usr/local/lib/aarch64-linux-gnu/pkgconfig:$PKG_CONFIG_PATH
export LIBCAMERA_IPA_MODULE_PATH=/usr/local/lib/aarch64-linux-gnu/libcamera/ipa

python3 - <<'PY'
import ctypes
import sys

# Try to load libcamera.so directly
try:
    lib = ctypes.CDLL('/usr/local/lib/aarch64-linux-gnu/libcamera.so')
    print('libcamera.so loaded ok')
except Exception as e:
    print(f'Failed to load libcamera: {e}')
    sys.exit(1)

# Try picamera2 from Pi fork
import sys
sys.path.insert(0, '/usr/local/lib/python3/dist-packages')

try:
    from picamera2 import Picamera2
    picam2 = Picamera2()
    print('Picamera2 loaded OK')
    picam2.start()
    picam2.capture_file('test.jpg')
    picam2.stop()
    print('SUCCESS')
except ImportError as e:
    print(f'picamera2 not available: {e}')
except Exception as e:
    print(f'Error: {e}')
PY

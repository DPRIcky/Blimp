python3 - <<'PY'
import cv2

cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("FAILED: could not open camera")
    raise SystemExit(1)

print("Press q to quit")

while True:
    ok, frame = cap.read()
    if not ok:
        print("FAILED: could not read frame")
        break

    cv2.imshow("Pi Camera V2", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
PY

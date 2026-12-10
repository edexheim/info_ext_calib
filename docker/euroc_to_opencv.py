"""Write <seq>/mav0/cam{0,1}/sensor_opencv.yaml (OpenCV FileStorage form of EuRoC sensor.yaml),
as required by EurocReader (README: 'duplicate sensor.yaml as sensor_opencv.yaml, add %YAML:1.0')."""
import re, sys, os
mav0 = sys.argv[1]
for cam in ("cam0", "cam1"):
    src = os.path.join(mav0, cam, "sensor.yaml")
    dst = os.path.join(mav0, cam, "sensor_opencv.yaml")
    txt = open(src).read()
    # T_BS -> !!opencv-matrix with dt: d
    txt = re.sub(r"T_BS:\n(\s+)cols:", r"T_BS: !!opencv-matrix\n\1dt: d\n\1cols:", txt)
    # intrinsics / distortion_coefficients are read into cv::Mat; OpenCV 4.2 only reads a Mat from an
    # !!opencv-matrix map (a plain YAML sequence triggers "isMap() in function operator[]")
    def mat(m):
        vals = [v.strip() for v in m.group(2).split(",") if v.strip()]
        return (f"{m.group(1)}: !!opencv-matrix\n  rows: 1\n  cols: {len(vals)}\n  dt: d\n"
                f"  data: [{', '.join(vals)}]")
    txt = re.sub(r"^(intrinsics|distortion_coefficients):\s*\[([^\]]*)\].*$", mat, txt, flags=re.M)
    txt = "%YAML:1.0\n" + txt
    open(dst, "w").write(txt)
    print("wrote", dst)

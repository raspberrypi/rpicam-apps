#!/usr/bin/env python3
#
# SPDX-License-Identifier: BSD-2-Clause
#
# Copyright (C) 2020, Raspberry Pi (Trading) Limited
#
# test.py - some automated testing for rpicam-apps

# These tests are very far from exhaustive, for which I apologise
# profusely, but still it's better than nothing. The rule going
# forward is that any new feature, or feature that needs a fix, must
# get a test in here.

import argparse
import fcntl
import json
import os
import os.path
import re
import subprocess
import sys
from timeit import default_timer as timer
import videodev2
import numpy as np


def detect_imx500():
    """Check if an IMX500 sensor is connected by scanning v4l-subdev sysfs entries."""
    for i in range(16):
        module_link = f"/sys/class/video4linux/v4l-subdev{i}/device/driver/module"
        try:
            target = os.readlink(module_link)
            if "imx500" in target:
                return True
        except OSError:
            continue
    return False


def detect_hailo():
    """Detect Hailo accelerator and return architecture string, or None if not found."""
    try:
        result = subprocess.run(
            ["hailortcli", "fw-control", "identify"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        if result.returncode == 0:
            for line in result.stdout.splitlines():
                if "Device Architecture" in line:
                    arch = line.split(":")[-1].strip()
                    if arch in ("HAILO8", "HAILO8L", "HAILO10H"):
                        return arch
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass
    return None


def detect_num_cameras(exe_dir):
    """Count the number of cameras detected by rpicam-hello --list-cameras."""
    import re

    try:
        executable = os.path.join(exe_dir, "rpicam-hello")
        result = subprocess.run(
            [executable, "--list-cameras"], capture_output=True, text=True, timeout=10
        )
        if result.returncode == 0:
            return len(re.findall(r"^\d+ : ", result.stdout, re.MULTILINE))
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass
    return 0


def get_max_camera_size(exe_dir):
    """Largest reported camera resolution as (W, H), or None if not detectable."""
    import re

    try:
        executable = os.path.join(exe_dir, "rpicam-hello")
        result = subprocess.run(
            [executable, "--list-cameras"], capture_output=True, text=True, timeout=10
        )
        if result.returncode != 0:
            return None
        sizes = re.findall(r"^\d+ : \S+ \[(\d+)x(\d+) ", result.stdout, re.MULTILINE)
        if not sizes:
            return None
        return max((int(w), int(h)) for w, h in sizes)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return None


def get_platform():
    platform = "vc4"
    try:
        for num in range(64):
            device = "/dev/video" + str(num)
            if os.path.exists(device):
                with open(device, "rb+", buffering=0) as fd:
                    caps = videodev2.v4l2_capability()
                    fcntl.ioctl(fd, videodev2.VIDIOC_QUERYCAP, caps)
                    decoded = videodev2.arr_to_str(caps.card)
                    if decoded == "pispbe":
                        platform = "pisp"
                        break
                    elif decoded == "unicam":
                        break
    except Exception:
        pass

    return platform


class TestFailure(Exception):
    def __init__(self, message):
        self.message = message
        super().__init__(self.message)


def check_exists(file, preamble):
    if not os.path.isfile(file):
        raise TestFailure(preamble + ": " + file + " not found")


def clean_dir(
    dir,
    exts=(
        ".jpg",
        ".png",
        ".bmp",
        ".dng",
        ".h264",
        ".mjpeg",
        ".raw",
        "log.txt",
        "timestamps.txt",
        "metadata.json",
        "metadata.txt",
    ),
):
    for file in os.listdir(dir):
        if file.endswith(exts):
            os.remove(os.path.join(dir, file))


def run_executable(args, logfile):
    start_time = timer()
    with open(logfile, "w") as logfile:
        p = subprocess.Popen(args, stdout=logfile, stderr=subprocess.STDOUT)
        p.communicate()
    time_taken = timer() - start_time
    return p.returncode, time_taken


def check_retcode(retcode, preamble):
    if retcode:
        raise TestFailure(preamble + " failed, return code " + str(retcode))


def check_time(time_taken, low, high, preamble):
    if time_taken < low or time_taken > high:
        raise TestFailure(
            preamble + " failed, time taken " + str(time_taken) + " seconds"
        )


def check_jpeg(file, preamble):
    # I haven't found a Python exif library that actually reads all the multiple image
    # tags (pyexiv2 does, but only runs on 64-bit systems... I mean, really??).
    # So we'll just use exiftool if it appears to be installed.
    try:
        p = subprocess.Popen(
            ["exiftool", file], stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        stdout = p.communicate()[0].decode("utf-8")
    except FileNotFoundError:
        print("WARNING:", preamble, "- exiftool not found")
        return
    if p.returncode:
        raise TestFailure(preamble + "- exiftool failed")
    if "Image Width" not in stdout:
        raise TestFailure(preamble + "- bad EXIF data")


def test_hello(exe_dir, output_dir, preview_dir):
    executable = os.path.join(exe_dir, "rpicam-hello")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable)
    check_exists(executable, "test_hello")
    clean_dir(output_dir)
    args = [executable]
    if preview_dir:
        args += ["--preview-libs", preview_dir]
    # "run test". Just see if the executable appeared to run.
    print("    run test")
    retcode, time_taken = run_executable(args + ["-t", "2000"], logfile)
    check_retcode(retcode, "test_hello: run test")
    check_time(time_taken, 1, 6, "test_hello: run test")

    # "roi test". Specify an roi and see if it blows up.
    print("    roi test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "--roi", "0.25,0.25,0.5,0.5"], logfile
    )
    check_retcode(retcode, "test_hello: roi test")
    check_time(time_taken, 1, 6, "test_hello: roi test")

    # "crops test". Specify an image crop with lores output and see if it blows up.
    # Lores must be <= ROI'd viewfinder; clamp to the sensor so this also passes
    # on smaller sensors (e.g. imx296 at 1456x1088 -> 728x544 viewfinder).
    print("    crop test")
    size = get_max_camera_size(exe_dir)
    if size:
        w, h = size
        lores_w = max(64, min(640, w // 2 - 64))
        lores_h = max(64, min(640, h // 2 - 64))
    else:
        lores_w, lores_h = 640, 640
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "--roi",
            "0.25,0.25,0.5,0.5",
            "--lores-width",
            str(lores_w),
            "--lores-height",
            str(lores_h),
        ],
        logfile,
    )
    check_retcode(retcode, "test_hello: crop test")
    check_time(time_taken, 1, 6, "test_hello: crop test")

    # "controls test". Specify some image controls and see if it blows up.
    print("    controls test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "--brightness",
            "0.2",
            "--contrast",
            "1.2",
            "--saturation",
            "1.3",
            "--sharpness",
            "1.5",
        ],
        logfile,
    )
    check_retcode(retcode, "test_hello: controls test")
    check_time(time_taken, 1, 6, "test_hello: controls test")

    # "controls test". Apply flips and see if it blows up.
    print("    flips test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "--hflip", "--vflip"], logfile
    )
    check_retcode(retcode, "test_hello: flips test")
    check_time(time_taken, 1, 6, "test_hello: flips test")

    # "no-raw". Run without a raw stream
    print("    no-raw test")
    retcode, time_taken = run_executable(args + ["-t", "2000", "--no-raw"], logfile)
    check_retcode(retcode, "test_hello: no-raw test")
    check_time(time_taken, 1, 6, "test_hello: no-raw test")

    # Multi-camera tests. Require at least 2 cameras.
    num_cameras = detect_num_cameras(exe_dir)
    if num_cameras < 2:
        print("    Skipping multi-camera tests - less than 2 cameras detected")
    else:
        # "camera selection test". Run with --camera 1 to verify non-default camera works.
        print("    camera selection test")
        retcode, time_taken = run_executable(
            args + ["-t", "2000", "--camera", "1"], logfile
        )
        check_retcode(retcode, "test_hello: camera selection test")
        check_time(time_taken, 1, 6, "test_hello: camera selection test")

        # "dual camera test". Run two cameras simultaneously.
        print("    dual camera test")
        logfile0 = os.path.join(output_dir, "log0.txt")
        logfile1 = os.path.join(output_dir, "log1.txt")
        args0 = [executable, "-t", "10000", "--camera", "0"]
        args1 = [executable, "-t", "10000", "--camera", "1"]
        if preview_dir:
            args0 += ["--preview-libs", preview_dir]
            args1 += ["--preview-libs", preview_dir]
        start_time = timer()
        with open(logfile0, "w") as lf0, open(logfile1, "w") as lf1:
            p0 = subprocess.Popen(args0, stdout=lf0, stderr=subprocess.STDOUT)
            p1 = subprocess.Popen(args1, stdout=lf1, stderr=subprocess.STDOUT)
            p0.communicate()
            p1.communicate()
        time_taken = timer() - start_time
        check_retcode(p0.returncode, "test_hello: dual camera test (camera 0)")
        check_retcode(p1.returncode, "test_hello: dual camera test (camera 1)")
        check_time(time_taken, 8, 20, "test_hello: dual camera test")

    print("rpicam-hello tests passed")


def test_preview(exe_dir, output_dir, preview_dir):
    executable = os.path.join(exe_dir, "rpicam-hello")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable, "preview backends")
    check_exists(executable, "test_preview")
    clean_dir(output_dir)

    # Run each preview backend for a couple of seconds. Whether a given backend
    # can actually open a window depends on the environment (a Wayland session for
    # wayland-egl, an X server for egl, a free DRM device for drm, Qt for qt), so a
    # backend that isn't available falls back and is reported as a warning rather
    # than a failure.
    for backend in ("drm", "egl", "wayland-egl", "qt"):
        print("   ", backend, "preview test")
        args = [executable, "-t", "2000", "--preview-backend", backend]
        if preview_dir:
            args += ["--preview-libs", preview_dir]
        retcode, time_taken = run_executable(args, logfile)
        check_retcode(retcode, "test_preview: " + backend + " test")
        check_time(time_taken, 1, 6, "test_preview: " + backend + " test")
        if ("Made " + backend + " preview window") not in open(logfile, "r").read():
            print(
                "WARNING: test_preview:",
                backend,
                "preview not available in this environment, test incomplete",
            )

    print("preview tests passed")


def check_size(file, limit, preamble):
    if os.path.getsize(file) < limit:
        raise TestFailure(preamble + " failed, file " + file + " too small")


def check_pixel_format(logfile, pixel_format, preamble):
    # libcamera logs the configured streams at INFO level, e.g.
    # "configuring streams: (0) 640x480-NV12/SMPTE170M ...". The line is only
    # absent if libcamera logging has been turned down, so skip the check then.
    log_text = open(logfile, "r").read()
    match = re.search(r"configuring streams: \(0\) \S+-(\w+)/", log_text)
    if match and match.group(1) != pixel_format:
        raise TestFailure(
            preamble + " failed, video stream format is " + match.group(1)
        )


def check_metadata(file, timestamp_file, preamble):
    try:
        with open(timestamp_file) as f:
            times = np.loadtxt(f)
    except Exception:
        raise TestFailure(preamble + " - could not read timestamps from file")
    try:
        with open(file) as f:
            data = json.load(f)
    except Exception:
        raise TestFailure(preamble + " - could not read data from file")
    if len(data) != len(times):
        raise TestFailure(
            preamble
            + " - metadata file has "
            + ("fewer" if len(data) < len(times) else "more")
            + " data points than timestamps file"
        )
    diffs = np.diff([x["SensorTimestamp"] for x in data]).astype(np.float64)
    t_diffs = np.diff(times)
    diffs /= 1000000
    if not np.allclose(diffs[2:4], t_diffs[2:4], rtol=0.01):
        print(diffs[2:4], t_diffs[2:4])
        raise TestFailure(preamble + " - metadata times don't match timestamps")


def check_single_metadata(file, preamble):
    try:
        with open(file) as f:
            data = json.load(f)
    except Exception:
        raise TestFailure(preamble + " - could not read data from file")
    if not isinstance(data, dict):
        raise TestFailure(preamble + " - metadata file is not a dict")
    try:
        if not isinstance(data["SensorTimestamp"], int):
            raise TestFailure(preamble + " - sensor timestamp is not an int")
    except KeyError:
        raise TestFailure(preamble + " - sensor timestamp is not present")


def check_metadata_txt(file, preamble):
    try:
        with open(file) as f:
            line1 = f.readline()
            line2 = f.readline()
            line3 = f.readline()
    except Exception:
        raise TestFailure(preamble + " - could not read data from file")
    try:
        assert "=" in line1
        assert "=" in line2
        assert "=" in line3
    except Exception:
        raise TestFailure(preamble + " - metadata file does not contain expected data")


def test_still(exe_dir, output_dir, preview_dir):
    platform = get_platform()
    executable = os.path.join(exe_dir, "rpicam-still")
    output_jpg = os.path.join(output_dir, "test.jpg")
    output_png = os.path.join(output_dir, "test.png")
    output_bmp = os.path.join(output_dir, "test.bmp")
    output_rgb48 = os.path.join(output_dir, "test.rgb")
    output_dng = os.path.join(output_dir, "test.dng")
    output_metadata = os.path.join(output_dir, "metadata.json")
    output_metadata_txt = os.path.join(output_dir, "metadata.txt")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable)
    check_exists(executable, "test_still")
    clean_dir(output_dir)
    args = [executable]
    if preview_dir:
        args += ["--preview-libs", preview_dir]
    # "jpg test". See if the executable appears to run and write an jpg output file.
    print("    jpg test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-o", output_jpg], logfile
    )
    check_retcode(retcode, "test_still: jpg test")
    check_time(time_taken, 1, 10, "test_still: jpg test")
    check_size(output_jpg, 1024, "test_still: jpg test")

    # "no-raw test". As above but without a raw stream.
    print("    no-raw test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-o", output_jpg, "--no-raw"], logfile
    )
    check_retcode(retcode, "test_still: no-raw test")
    check_time(time_taken, 1, 10, "test_still: no-raw test")
    check_size(output_jpg, 1024, "test_still: no-raw test")

    # "zsl test". As above, but with zsl enabled
    print("    zsl test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-o", output_jpg, "--zsl"], logfile
    )
    check_retcode(retcode, "test_still: zsl test")
    check_time(time_taken, 1, 10, "test_still: zsl test")
    check_size(output_jpg, 1024, "test_still: zsl test")

    # "immediate test". Immediate capture test
    print("    immediate test")
    retcode, time_taken = run_executable(
        args
        + [
            "-o",
            output_jpg,
            "--immediate",
            "--shutter",
            "20000",
            "--gain",
            "1.0",
            "--awbgains",
            "1.5,1.2",
        ],
        logfile,
    )
    check_retcode(retcode, "test_still: immediate test")
    check_time(time_taken, 0.2, 8, "test_still: immediate test")
    check_size(output_jpg, 1024, "test_still: immediate test")

    # "png test". As above, but write a png.
    print("    png test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-e", "png", "-o", output_png], logfile
    )
    check_retcode(retcode, "test_still: png test")
    check_time(time_taken, 1, 10, "test_still: png test")
    check_size(output_png, 1024, "test_still: png test")

    # "bmp test". As above, but write a bmp.
    print("    bmp test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-e", "bmp", "-o", output_bmp], logfile
    )
    check_retcode(retcode, "test_still: bmp test")
    check_time(time_taken, 1, 10, "test_still: bmp test")
    check_size(output_png, 1024, "test_still: bmp test")

    if platform == "pisp":
        # "rgb48 test". Writes a 16bpp RGB raw image.
        print("    48bpp test")
        retcode, time_taken = run_executable(
            args + ["-t", "1000", "-e", "rgb48", "-o", output_rgb48], logfile
        )
        check_retcode(retcode, "test_still: rgb48 test")
        check_time(time_taken, 1.2, 10, "test_still: rgb48 test")
        check_size(output_rgb48, 1024 * 1024, "test_still: rgb48 test")

    # "dng test". Write a dng along with the jpg.
    print("    dng test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-o", output_jpg, "-r"], logfile
    )
    check_retcode(retcode, "test_still: dng test")
    check_time(time_taken, 1, 10, "test_still: dng test")
    check_size(output_jpg, 1024, "test_still: dng test")
    check_size(output_dng, 1024 * 1024, "test_still: dng test")

    # "timelapse test". Check that a timelapse sequence captures more than one jpg.
    print("    timelapse test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "10000",
            "--timelapse",
            "3500",
            "-o",
            os.path.join(output_dir, "test%03d.jpg"),
        ],
        logfile,
    )
    check_retcode(retcode, "test_still: timelapse test")
    check_time(time_taken, 9, 20, "test_still: timelapse test")
    check_size(
        os.path.join(output_dir, "test000.jpg"), 1024, "test_still: timelapse test"
    )
    check_size(
        os.path.join(output_dir, "test001.jpg"), 1024, "test_still: timelapse test"
    )
    if os.path.isfile(os.path.join(output_dir, "test002.jpg")):
        raise ("test_still: timelapse test, unexpected output file")

    # "metadata test". Check that the json metadata file is written and looks sensible
    print("    metadata test")
    retcode, time_taken = run_executable(
        args + ["-t", "1000", "-o", output_jpg, "--metadata", output_metadata], logfile
    )
    check_retcode(retcode, "test_still: metadata test")
    check_time(time_taken, 1, 8, "test_still: metadata test")
    check_size(output_jpg, 1024, "test_still: metadata test")
    check_single_metadata(output_metadata, "test_still: metadata test")

    # "metadata txt test". Check that the txt metadata file is written and looks sensible
    print("    metadata txt test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "1000",
            "-o",
            output_jpg,
            "--metadata",
            output_metadata_txt,
            "--metadata-format",
            "txt",
        ],
        logfile,
    )
    check_retcode(retcode, "test_still: metadata txt test")
    check_time(time_taken, 1, 8, "test_still: metadata txt test")
    check_size(output_jpg, 1024, "test_still: metadata txt test")
    check_metadata_txt(output_metadata_txt, "test_still: metadata txt test")

    print("rpicam-still tests passed")


def check_jpeg_shutter(file, shutter_string, iso_string, preamble):
    # Verify that the expected shutter_string and iso_string are in the exif.
    # ISO is checked with a +/-2 tolerance because IPAs quantise analogue gain
    # to discrete sensor steps, so e.g. --gain 2.0 may yield ISO 199 not 200.
    try:
        p = subprocess.Popen(
            ["exiftool", file], stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        stdout = p.communicate()[0].decode("utf-8").split("\n")
    except FileNotFoundError:
        print("WARNING:", preamble, "- exiftool not found")
        return
    shutter_line = [line for line in stdout if "Shutter Speed" in line]
    if len(shutter_line) != 1:
        print("WARNING:", preamble, "- shutter speed not matched")
    elif shutter_string not in shutter_line[0]:
        raise TestFailure(preamble + " - bad shutter value")
    iso_line = [line for line in stdout if "ISO" in line]
    if len(iso_line) != 1:
        print("WARNING:", preamble, "- ISO not matched")
    else:
        import re as _re

        m = _re.search(r"\d+", iso_line[0].split(":", 1)[-1])
        if not m:
            print("WARNING:", preamble, "- ISO value not parseable")
        elif abs(int(m.group(0)) - int(iso_string)) > 2:
            raise TestFailure(
                preamble
                + f" - bad ISO value (expected ~{iso_string}, got {m.group(0)})"
            )


def test_jpeg(exe_dir, output_dir):
    executable = os.path.join(exe_dir, "rpicam-jpeg")
    output_jpg = os.path.join(output_dir, "test.jpg")
    output_shutter = os.path.join(output_dir, "shutter.jpg")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable)
    check_exists(executable, "test_jpeg")
    clean_dir(output_dir)

    # "jpg test". See if the executable appears to run and write an jpg output file.
    print("    jpg test")
    retcode, time_taken = run_executable(
        [executable, "-t", "1000", "-o", output_jpg], logfile
    )
    check_retcode(retcode, "test_jpeg: jpg test")
    check_time(time_taken, 1, 10, "test_jpeg: jpg test")
    check_size(output_jpg, 1024, "test_jpeg: jpg test")
    # For this one, we're actually going to peak inside the jpeg.
    check_jpeg(output_jpg, "test_jpeg: jpg test")

    # "isolation test". As above, but force IPA to run is "isolation" mode.
    # Disabled for now due to https://bugs.libcamera.org/show_bug.cgi?id=137
    # print("    isolation test")
    # os.environ['LIBCAMERA_IPA_FORCE_ISOLATION'] = 'true'
    # retcode, time_taken = run_executable([executable, '-t', '1000', '-o', output_jpg],
    #                                     logfile)
    # os.environ.pop('LIBCAMERA_IPA_FORCE_ISOLATION')
    # check_retcode(retcode, "test_jpeg: isolation test")
    # check_time(time_taken, 1, 8, "test_jpeg: isolation test")
    # check_size(output_jpg, 1024, "test_jpeg: isolation test")
    # For this one, we're actually going to peak inside the jpeg.
    # check_jpeg(output_jpg, "test_jpeg: isolation test")

    # "shutter test". See if we appear to get the shutter/gain we asked for.
    print("    shutter test")
    retcode, time_taken = run_executable(
        [
            executable,
            "-t",
            "1000",
            "-o",
            output_shutter,
            "--shutter",
            "20000",
            "--gain",
            "2.0",
            "--awbgains",
            "1.0,1.0",
        ],
        logfile,
    )
    check_retcode(retcode, "test_jpeg: shutter test")
    check_time(time_taken, 1, 8, "test_jpeg: shutter test")
    check_size(output_shutter, 1024, "test_jpeg: shutter test")
    check_jpeg_shutter(output_shutter, "1/50", "200", "test_jpeg: shutter test")

    print("rpicam-jpeg tests passed")


def check_timestamps(file, preamble):
    try:
        with open(file) as f:
            line1 = f.readline()
            line2 = f.readline()
            line3 = f.readline()
    except Exception:
        raise TestFailure(preamble + " - could not read data from file")
    if not line1.startswith("# timecode format"):
        raise TestFailure(preamble + " - bad file header")
    try:
        t2 = float(line2)
        t3 = float(line3)
    except Exception:
        raise TestFailure(preamble + " - timestamp file contains non-numeric values")
    if t2 >= t3:
        raise TestFailure(preamble + " - timestamps not increasing")


def test_vid(exe_dir, output_dir, preview_dir, encoder_dir):
    platform = get_platform()
    executable = os.path.join(exe_dir, "rpicam-vid")
    output_h264 = os.path.join(output_dir, "test.h264")
    output_mkv = os.path.join(output_dir, "test.mkv")
    output_mp4 = os.path.join(output_dir, "test.mp4")
    output_mjpeg = os.path.join(output_dir, "test.mjpeg")
    output_circular = os.path.join(output_dir, "circular.h264")
    output_pause = os.path.join(output_dir, "pause.h264")
    output_timestamps = os.path.join(output_dir, "timestamps.txt")
    output_metadata = os.path.join(output_dir, "metadata.json")
    output_metadata_txt = os.path.join(output_dir, "metadata.txt")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable)
    check_exists(executable, "test_vid")
    clean_dir(output_dir)
    args = [executable]
    if preview_dir:
        args += ["--preview-libs", preview_dir]
    if encoder_dir:
        args += ["--encoder-libs", encoder_dir]
    # "h264 test". See if the executable appears to run and write an h264 output file.
    print("    h264 test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "-o", output_h264], logfile
    )
    check_retcode(retcode, "test_vid: h264 test")
    check_time(time_taken, 2, 6, "test_vid: h264 test")
    check_size(output_h264, 1024, "test_vid: h264 test")

    # "no-raw". As above, but with no raw stream
    print("    h264 no-raw ltest")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "-o", output_h264, "--no-raw"], logfile
    )
    check_retcode(retcode, "test_vid: no-raw test")
    check_time(time_taken, 2, 6, "test_vid: no-raw test")
    check_size(output_h264, 1024, "test_vid: no-raw test")

    # "libav x264 mkv test". See if the executable appears to run and write an mkv output file.
    print("    libav libx264 mkv test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "-o",
            output_mkv,
            "--codec",
            "libav",
            "--libav-video-codec",
            "libx264",
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: libav libx264 mkv test")
    check_time(time_taken, 2, 6, "test_vid: libav libx264 mkv test")
    check_size(output_mkv, 1024, "test_vid: libav libx264 mkv test")

    # "libav x264 mp4 test". As above, but with mp4
    print("    libav libx264 mp4 test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "-o",
            output_mp4,
            "--codec",
            "libav",
            "--libav-video-codec",
            "libx264",
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: libav libx264 mp4 test")
    check_time(time_taken, 2, 6, "test_vid: libav libx264 mp4 test")
    check_size(output_mp4, 1024, "test_vid: libav libx264 mp4 test")

    # "libav x264 options test". See if the executable appears to run and write an h264 output file with codec options.
    print("    libav libx264 options test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "-o",
            output_h264,
            "--codec",
            "libav",
            "--libav-video-codec",
            "libx264",
            "--libav-video-codec-opts",
            "preset=ultrafast;profile=high;partitions=i8x8,i4x4",
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: libav libx264 options test")
    check_time(time_taken, 2, 6, "test_vid: libav libx264 options test")
    check_size(output_h264, 1024, "test_vid: libav libx264 options test")

    # "mjpeg test". As above, but write an mjpeg file.
    print("    mjpeg test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "--codec", "mjpeg", "-o", output_mjpeg], logfile
    )
    check_retcode(retcode, "test_vid: mjpeg test")
    check_time(time_taken, 2, 6, "test_vid: mjpeg test")
    check_size(output_mjpeg, 1024, "test_vid: mjpeg test")

    # The NV12 libx264 test only runs on Pi 5, after which the remaining
    # tests are skipped.
    if platform == "pisp":
        # "libav x264 nv12 mkv test". As the libav libx264 mkv test, but with an NV12 video stream.
        print("    libav libx264 nv12 mkv test")
        libx264 = ["--codec", "libav", "--libav-video-codec", "libx264"]
        nv12 = ["--pixel-format", "nv12"]
        retcode, time_taken = run_executable(
            args + ["-t", "2000", *libx264, *nv12, "-o", output_mkv], logfile
        )
        check_retcode(retcode, "test_vid: libav libx264 nv12 mkv test")
        check_time(time_taken, 2, 6, "test_vid: libav libx264 nv12 mkv test")
        check_size(output_mkv, 1024, "test_vid: libav libx264 nv12 mkv test")
        check_pixel_format(logfile, "NV12", "test_vid: libav libx264 nv12 mkv test")

        print("skipping unsupported Pi 5 rpicam-vid tests")
        return

    # "segment test". As above, write the output in single frame segements.
    print("    segment test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "--codec",
            "mjpeg",
            "--segment",
            "1",
            "-o",
            os.path.join(output_dir, "test%03d.jpg"),
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: segment test")
    check_time(time_taken, 2, 6, "test_vid: segment test")
    # A bug in commit b20dc097621a trunctated each jpg to 4096 bytes, so check against 4100:
    check_size(os.path.join(output_dir, "test035.jpg"), 4100, "test_vid: segment test")

    # "circular test". Test circular buffer (really we should wait for it to wrap...)
    print("    circular test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "--inline", "--circular", "-o", output_circular], logfile
    )
    check_retcode(retcode, "test_vid: circular test")
    check_time(time_taken, 2, 6, "test_vid: circular test")
    check_size(output_circular, 1024, "test_vid: circular test")

    # "pause test". Should be no output file if we start 'paused'.
    print("    pause test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "--inline", "--initial", "pause", "-o", output_pause],
        logfile,
    )
    check_retcode(retcode, "test_vid: pause test")
    check_time(time_taken, 2, 6, "test_vid: pause test")
    if os.path.isfile(output_pause):
        raise TestFailure("test_vid: pause test - output file was not expected")

    # "timestamp test". Check that the timestamp file is written and looks sensible.
    print("    timestamp test")
    retcode, time_taken = run_executable(
        args + ["-t", "2000", "-o", output_h264, "--save-pts", output_timestamps],
        logfile,
    )
    check_retcode(retcode, "test_vid: timestamp test")
    check_time(time_taken, 2, 6, "test_vid: timestamp test")
    check_size(output_h264, 1024, "test_vid: timestamp test")
    check_timestamps(output_timestamps, "test_vid: timestamp test")

    # "metadata test". Check that the json metadata file is written and looks sensible
    print("    metadata test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "-o",
            output_h264,
            "--save-pts",
            output_timestamps,
            "--metadata",
            output_metadata,
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: metadata test")
    check_time(time_taken, 2, 6, "test_vid: metadata test")
    check_size(output_h264, 1024, "test_vid: metadata test")
    check_metadata(output_metadata, output_timestamps, "test_vid: metadata test")

    # "metadata txt test". Check that the txt metadata file is written and looks sensible
    print("    metadata txt test")
    retcode, time_taken = run_executable(
        args
        + [
            "-t",
            "2000",
            "-o",
            output_h264,
            "--metadata",
            output_metadata_txt,
            "--metadata-format",
            "txt",
        ],
        logfile,
    )
    check_retcode(retcode, "test_vid: metadata txt test")
    check_time(time_taken, 2, 6, "test_vid: metadata txt test")
    check_size(output_h264, 1024, "test_vid: metadata txt test")
    check_metadata_txt(output_metadata_txt, "test_vid: metadata txt test")

    print("rpicam-vid tests passed")


def test_raw(exe_dir, output_dir):
    executable = os.path.join(exe_dir, "rpicam-raw")
    output_raw = os.path.join(output_dir, "test.raw")
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing", executable)
    check_exists(executable, "test_raw")
    clean_dir(output_dir)

    # "raw test". See if the executable appears to run and write an output file.
    print("    raw test")
    retcode, time_taken = run_executable(
        [executable, "-t", "2000", "-o", output_raw], logfile
    )
    check_retcode(retcode, "test_vid: raw test")
    check_time(time_taken, 2, 8, "test_vid: raw test")
    check_size(output_raw, 1024, "test_vid: raw test")

    print("rpicam-raw tests passed")


def test_post_processing(exe_dir, output_dir, json_dir, postproc_dir):
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing post-processing")
    clean_dir(output_dir)

    # "negate test". See if negate stage appears to run.
    print("    negate test")
    executable = os.path.join(exe_dir, "rpicam-hello")
    check_exists(executable, "post-processing")
    json_file = os.path.join(json_dir, "negate.json")
    check_exists(json_file, "post-processing")
    args = [executable, "-t", "2000", "--post-process-file", json_file]
    if postproc_dir:
        args += ["--post-process-libs", postproc_dir]
    retcode, time_taken = run_executable(args, logfile)
    check_retcode(retcode, "test_post_processing: negate test")
    check_time(time_taken, 2, 8, "test_post_processing: negate test")

    # "hdr test". Take an HDR capture.
    print("    hdr test")
    executable = os.path.join(exe_dir, "rpicam-still")
    check_exists(executable, "post-processing")
    output_hdr = os.path.join(output_dir, "hdr.jpg")
    json_file = os.path.join(json_dir, "hdr.json")
    check_exists(json_file, "post-processing")
    retcode, time_taken = run_executable(
        [
            executable,
            "-t",
            "2000",
            "--denoise",
            "cdn_off",
            "--ev",
            "-2",
            "-o",
            output_hdr,
            "--post-process-file",
            json_file,
        ],
        logfile,
    )
    check_retcode(retcode, "test_post_processing: hdr test")
    check_time(time_taken, 2, 12, "test_post_processing: hdr test")
    check_size(output_hdr, 1024, "test_post_processing: hdr test")

    # "sobel test". Try to run a stage that uses OpenCV.
    print("    sobel test")
    executable = os.path.join(exe_dir, "rpicam-hello")
    check_exists(executable, "post-processing")
    json_file = os.path.join(json_dir, "sobel_cv.json")
    check_exists(json_file, "post-processing")
    retcode, time_taken = run_executable(
        [
            executable,
            "-t",
            "2000",
            "--viewfinder-width",
            "1024",
            "--viewfinder-height",
            "768",
            "--post-process-file",
            json_file,
        ],
        logfile,
    )
    check_retcode(retcode, "test_post_processing: sobel test")
    check_time(time_taken, 2, 8, "test_post_processing: sobel test")
    if open(logfile, "r").read().find("No post processing stage found") >= 0:
        print(
            "WARNING: test_post_processing: sobel test - missing stages, test incomplete"
        )

    # "detect test". Try to run a stage that uses TFLite.
    print("    detect test")
    executable = os.path.join(exe_dir, "rpicam-hello")
    check_exists(executable, "post-processing")
    json_file = os.path.join(json_dir, "object_detect_tf.json")
    # Not finding the JSON / model files, or the stage not loading, produce warnings but are not errors.
    try:
        check_exists(json_file, "post-processing")
        json_object = json.load(open(json_file, "r"))
        model_file = json_object["object_detect_tf"]["model_file"]
        labels_file = json_object["object_detect_tf"]["labels_file"]
        check_exists(model_file, "post-processing")
        check_exists(labels_file, "post-processing")
    except Exception:
        print(
            "WARNING: test_post_processing: detect test - model unavailable, skipping test"
        )
    else:
        retcode, time_taken = run_executable(
            [
                executable,
                "-t",
                "2000",
                "--lores-width",
                "400",
                "--lores-height",
                "300",
                "--post-process-file",
                json_file,
            ],
            logfile,
        )
        check_retcode(retcode, "test_post_processing: detect test")
        check_time(time_taken, 2, 8, "test_post_processing: detect test")
        log_text = open(logfile, "r").read()
        if log_text.find("No post processing stage found") >= 0:
            print(
                "WARNING: test_post_processing: detect test - missing stages, test incomplete"
            )
        else:
            if (
                log_text.find("Inference time") < 0
            ):  # relies on "verbose" being set in the JSON
                raise TestFailure(
                    "test_post_processing: detect test - TFLite model did not run"
                )

    # IMX500 tests - only if hardware detected.
    if detect_imx500():
        test_imx500(exe_dir, output_dir, json_dir, postproc_dir)
    else:
        print("Skipping IMX500 tests - no IMX500 sensor detected")

    # Hailo tests - only if hardware detected.
    if detect_hailo():
        test_hailo(exe_dir, output_dir, json_dir, postproc_dir)
    else:
        print("Skipping Hailo tests - no Hailo device detected")

    print("post-processing tests passed")


def test_imx500(exe_dir, output_dir, json_dir, postproc_dir):
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing IMX500 post-processing")
    clean_dir(output_dir)

    # Check that the IMX500 post-processing library is available.
    if postproc_dir:
        imx500_so = os.path.join(postproc_dir, "imx500-postproc.so")
        if not os.path.isfile(imx500_so):
            print(
                "WARNING: imx500-postproc.so not found in",
                postproc_dir,
                "- skipping IMX500 tests",
            )
            return

    executable = os.path.join(exe_dir, "rpicam-hello")
    check_exists(executable, "test_imx500")

    # "object detection test". Run IMX500 MobileNet SSD object detection.
    print("    object detection test")
    json_file = os.path.join(json_dir, "imx500_mobilenet_ssd.json")
    check_exists(json_file, "test_imx500")
    try:
        json_object = json.load(open(json_file, "r"))
        stage_name = list(json_object.keys())[0]
        network_file = json_object[stage_name]["network_file"]
        check_exists(network_file, "test_imx500")
    except Exception:
        print(
            "WARNING: test_imx500: object detection test - model unavailable, skipping test"
        )
    else:
        args = [executable, "-t", "5000", "--post-process-file", json_file]
        if postproc_dir:
            args += ["--post-process-libs", postproc_dir]
        retcode, time_taken = run_executable(args, logfile)
        check_retcode(retcode, "test_imx500: object detection test")
        check_time(time_taken, 3, 360, "test_imx500: object detection test")
        log_text = open(logfile, "r").read()
        if "No post processing stage found" in log_text:
            print(
                "WARNING: test_imx500: object detection test - missing stages, test incomplete"
            )

    # "posenet test". Run IMX500 posenet.
    print("    posenet test")
    json_file = os.path.join(json_dir, "imx500_posenet.json")
    check_exists(json_file, "test_imx500")
    try:
        json_object = json.load(open(json_file, "r"))
        stage_name = list(json_object.keys())[0]
        network_file = json_object[stage_name]["network_file"]
        check_exists(network_file, "test_imx500")
    except Exception:
        print("WARNING: test_imx500: posenet test - model unavailable, skipping test")
    else:
        args = [executable, "-t", "5000", "--post-process-file", json_file]
        if postproc_dir:
            args += ["--post-process-libs", postproc_dir]
        retcode, time_taken = run_executable(args, logfile)
        check_retcode(retcode, "test_imx500: posenet test")
        check_time(time_taken, 3, 360, "test_imx500: posenet test")
        log_text = open(logfile, "r").read()
        if "No post processing stage found" in log_text:
            print(
                "WARNING: test_imx500: posenet test - missing stages, test incomplete"
            )

    print("IMX500 tests passed")


def test_hailo(exe_dir, output_dir, json_dir, postproc_dir):
    logfile = os.path.join(output_dir, "log.txt")
    print("Testing Hailo post-processing")
    clean_dir(output_dir)

    # Check that the Hailo post-processing library is available.
    if postproc_dir:
        hailo_so = os.path.join(postproc_dir, "hailo-postproc.so")
        if not os.path.isfile(hailo_so):
            print(
                "WARNING: hailo-postproc.so not found in",
                postproc_dir,
                "- skipping Hailo tests",
            )
            return

    executable = os.path.join(exe_dir, "rpicam-hello")
    check_exists(executable, "test_hailo")

    tests = [
        ("yolo inference test", "hailo_yolov8_inference.json"),
        ("classifier test", "hailo_classifier.json"),
        ("pose estimation test", "hailo_yolov8_pose.json"),
    ]

    for test_name, json_name in tests:
        print("   ", test_name)
        json_file = os.path.join(json_dir, json_name)
        check_exists(json_file, "test_hailo")

        args = [
            executable,
            "-t",
            "5000",
            "--post-process-file",
            json_file,
            "--lores-width",
            "640",
            "--lores-height",
            "640",
        ]
        if postproc_dir:
            args += ["--post-process-libs", postproc_dir]
        retcode, time_taken = run_executable(args, logfile)
        check_retcode(retcode, "test_hailo: " + test_name)
        check_time(time_taken, 3, 20, "test_hailo: " + test_name)
        log_text = open(logfile, "r").read()
        if "No post processing stage found" in log_text:
            print(
                "WARNING: test_hailo:", test_name, "- missing stages, test incomplete"
            )

    print("Hailo tests passed")


def test_all(
    apps, exe_dir, output_dir, json_dir, postproc_dir, preview_dir, encoder_dir
):
    try:
        if "hello" in apps:
            test_hello(exe_dir, output_dir, preview_dir)
        if "preview" in apps:
            test_preview(exe_dir, output_dir, preview_dir)
        if "still" in apps:
            test_still(exe_dir, output_dir, preview_dir)
        if "jpeg" in apps:
            test_jpeg(exe_dir, output_dir)
        if "vid" in apps:
            test_vid(exe_dir, output_dir, preview_dir, encoder_dir)
        if "raw" in apps:
            test_raw(exe_dir, output_dir)
        if "post-processing" in apps:
            test_post_processing(exe_dir, output_dir, json_dir, postproc_dir)

        print("All tests passed")
        clean_dir(output_dir)

    except TestFailure as e:
        print("ERROR:", e)
        sys.exit(1)

    return


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="rpicam-apps automated tests")
    parser.add_argument(
        "--apps",
        "-a",
        action="store",
        default="hello,preview,still,vid,jpeg,raw,post-processing",
        help="List of apps to test",
    )
    parser.add_argument(
        "--exe-dir",
        "-d",
        action="store",
        default="build",
        help="Directory name for executables to test",
    )
    parser.add_argument(
        "--output-dir",
        "-o",
        action="store",
        default=".",
        help="Directory name for output files",
    )
    parser.add_argument(
        "--json-dir",
        "-j",
        action="store",
        default=".",
        help="Directory name for JSON post-processing files",
    )
    parser.add_argument(
        "--post-process-libs",
        "-p",
        action="store",
        default=None,
        help="Directory name custom post-processing libraries",
    )
    parser.add_argument(
        "--preview-libs",
        action="store",
        default=None,
        help="Directory name custom preview libraries",
    )
    parser.add_argument(
        "--encoder-libs",
        action="store",
        default=None,
        help="Directory name custom encoder libraries",
    )
    args = parser.parse_args()
    apps = args.apps.split(",")
    exe_dir = args.exe_dir.rstrip("/")
    output_dir = args.output_dir
    json_dir = args.json_dir
    postproc_dir = args.post_process_libs
    preview_dir = args.preview_libs
    encoder_dir = args.encoder_libs
    print(
        "Exe_dir:",
        exe_dir,
        "Output_dir:",
        output_dir,
        "Json_dir:",
        json_dir,
        "Postproc_dir:",
        postproc_dir,
        "Preview dir:",
        preview_dir,
        "Encoder dir:",
        encoder_dir,
    )
    test_all(
        apps, exe_dir, output_dir, json_dir, postproc_dir, preview_dir, encoder_dir
    )

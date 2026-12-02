"""record_video.sh: which streams it records (the camera Pi's, from machines/orin.yaml)."""

from pathlib import Path
import subprocess

TOOLS = Path(__file__).resolve().parents[1]


def streams(*args):
    done = subprocess.run(['bash', str(TOOLS / 'record_video.sh'), '--print', *args],
                          capture_output=True, text=True, check=True)
    return done.stdout.split()


def test_the_streams_come_from_the_orins_machine_file():
    urls = streams()
    assert urls == [f'rtsp://{urls[0].split("/")[2].split(":")[0]}:8554/front_left',
                    f'rtsp://{urls[0].split("/")[2].split(":")[0]}:8554/front_right']
    assert urls[0].startswith('rtsp://192.168.')


def test_a_host_and_cameras_given_win():
    assert streams('127.0.0.1', 'rear') == ['rtsp://127.0.0.1:8554/rear']


def test_record_sh_takes_video_beside_lidar():
    text = (TOOLS / 'record.sh').read_text()
    assert '--video' in text and 'tools/record_video.sh "$out/video"' in text

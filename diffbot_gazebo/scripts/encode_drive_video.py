#!/usr/bin/env python3
"""Cut the camera's frames to the drive, encode them as an MP4 video, check it, describe it.

record_drive_video.sh runs this after the simulation has stopped. drive_for_video.py noted how
many frames the camera had saved when the drive started and when it ended. The video starts
pad seconds of simulation time before the drive and ends pad seconds after it. With lockstep,
the camera saves a frame every 1/rate s of simulation time, so a video with rate frames per
second shows the drive at the speed of simulation time, however slowly the computer ran it.

1. Select the padded clip and check the camera's frame sequence and rate.
2. Encode H.264 in MP4. Skip input metadata and remove supplemental enhancement information
   (SEI), including x264's settings. Encoded bytes can depend on the tool versions.
3. Check the stream with ffprobe and decode the entire video before publishing the file.
4. Write the model, commit, commands, software and settings to JSON.

Usage: encode_drive_video.py --frames DIR --drive DRIVE_JSON --world WORLD --model MODEL
                             [--lockstep] --video VIDEO_MP4 --info VIDEO_JSON
"""
import argparse
from fractions import Fraction
import json
import math
import os
import re
import subprocess
import tempfile
from typing import Any
from typing import Callable
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Set
import xml.etree.ElementTree as ET

from video_drive import Drive
from video_drive import read_drive

# The camera saves frames as <sensor's scoped name>-<number>.jpg, numbered from 0 with at least
# four digits (Gazebo's Camera.cc)
FRAME_NAME = re.compile(r'(?P<prefix>.+)-(?P<number>\d{4,})\.jpg')
# How far the frames per second of simulation time may be from the camera's rate. With
# lockstep they match, apart from a frame that was being written while drive_for_video.py
# counted. Without lockstep, Gazebo drops frames and the video would play too fast
FRAME_RATE_TOLERANCE = 0.03
# x264's constant quality, lower is better: 26 instead of its default 23 made a 20 s clip of
# DiffBot about a third smaller (205 instead of 316 kB) when the recording was tried out
CRF = 26
PRESET = 'slow'
PIXEL_FORMAT = 'yuv420p'


class RenderSettings(NamedTuple):
    """The camera's image size (pixels) and rate (frames per second of simulation time).

    shadows tells whether the world renders shadows.
    """

    width: int
    height: int
    rate: float
    shadows: bool


class SavedFrames(NamedTuple):
    """The camera's frames: their file names as a pattern for ffmpeg (%04d), and how many."""

    pattern: str
    total: int


class Clip(NamedTuple):
    """The frames of the video: the first frame's number and how many frames follow."""

    first: int
    length: int


class VideoProbe(NamedTuple):
    """What ffprobe reports of the encoded video's stream."""

    codec: str
    width: int
    height: int
    pixel_format: str
    frame_rate: Fraction
    frames: int
    duration: float


def read_element_text(world: ET.Element, path: str) -> str:
    """Return the text of the world's element at path, or raise ValueError if it has none."""
    text = world.findtext(path)
    if text is None:
        raise ValueError(f'the world has no {path}')
    return text


def read_render_settings(world_path: str) -> RenderSettings:
    """Return the video camera's settings and the shadows from the world that Gazebo used."""
    world = ET.parse(world_path).getroot()
    camera = 'world/model[@name="video_camera"]/link/sensor'
    return RenderSettings(width=int(read_element_text(world, f'{camera}/camera/image/width')),
                          height=int(read_element_text(world, f'{camera}/camera/image/height')),
                          rate=float(read_element_text(world, f'{camera}/update_rate')),
                          shadows=read_element_text(world, 'world/scene/shadows') == 'true')


class FrameSequence(NamedTuple):
    """The camera names and frame numbers found in the recording folder."""

    prefixes: Set[str]
    numbers: List[int]


def read_frame_sequence(frames_dir: str) -> FrameSequence:
    """Collect the camera names and numbers from Gazebo's JPEG names."""
    sequence = FrameSequence(set(), [])
    for name in os.listdir(frames_dir):
        match = FRAME_NAME.fullmatch(name)
        if match:
            sequence.prefixes.add(match['prefix'])
            sequence.numbers.append(int(match['number']))
    return sequence


def check_camera(sequence: FrameSequence) -> None:
    """Require frames from one camera."""
    if len(sequence.prefixes) != 1:
        raise ValueError(f'expected frames from one camera, found {sequence.prefixes}')


def check_continuity(sequence: FrameSequence) -> None:
    """Require every frame from zero, exactly once."""
    if sorted(sequence.numbers) != list(range(len(sequence.numbers))):
        raise ValueError('frames are missing or duplicated')


FRAME_CHECKS = (check_camera, check_continuity)


def find_frames(frames_dir: str) -> SavedFrames:
    """Return a checked sequence as an ffmpeg pattern and a frame count."""
    sequence = read_frame_sequence(frames_dir)
    for check in FRAME_CHECKS:
        check(sequence)
    prefix = next(iter(sequence.prefixes))
    return SavedFrames(pattern=os.path.join(frames_dir, prefix + '-%04d.jpg'),
                       total=len(sequence.numbers))


def measure_frame_rate(drive: Drive) -> float:
    """Return the number of frames saved per second of simulation time during the drive."""
    frames = drive.end.frames - drive.start.frames
    duration = drive.end.sim_time - drive.start.sim_time
    return frames / duration


def check_frame_rate(measured_rate: float, rate: float) -> None:
    """Reject a drive that would play back at the wrong speed."""
    if abs(measured_rate - rate) > FRAME_RATE_TOLERANCE * rate:
        raise ValueError(f'the camera saved {measured_rate:.1f} frames per second of simulation '
                         f'time instead of {rate:g}: does Gazebo run with lockstep?')


def select_clip(drive: Drive, rate: float, saved_frames: int) -> Clip:
    """Return the drive with padding at each end, excluding the last saved frame.

    The camera may still have been writing that frame when the simulation stopped.
    """
    pad_frames = round(drive.pad * rate)
    first = drive.start.frames - pad_frames
    end = drive.end.frames + pad_frames
    if first < 0:
        raise ValueError(f'the drive started after {drive.start.frames} frames, too '
                         f'early for {pad_frames} frames of padding')
    if end >= saved_frames:
        raise ValueError(f'the camera saved {saved_frames} frames, the video needs more than '
                         f'{end}')
    return Clip(first=first, length=end - first)


def encode(frames: SavedFrames, clip: Clip, rate: float, video_path: str) -> None:
    """Encode the clip's frames as an H.264 MP4 at rate frames per second."""
    subprocess.run(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-y',
         '-framerate', f'{rate:g}', '-start_number', str(clip.first), '-i', frames.pattern,
         '-frames:v', str(clip.length), '-an',
         # Convert full-range JPEG samples to video range. Some ffmpeg versions otherwise
         # carry the JPEG range into H.264 even with -pix_fmt yuv420p.
         '-vf', 'scale=out_range=tv', '-color_range', 'tv',
         '-c:v', 'libx264', '-preset', PRESET, '-crf', str(CRF), '-pix_fmt', PIXEL_FORMAT,
         # Skip input metadata, suppress encoder tags and remove H.264 SEI units (type 6).
         # faststart puts the index first for playback on the web.
         '-map_metadata', '-1', '-fflags', '+bitexact', '-flags:v', '+bitexact',
         '-bsf:v', 'filter_units=remove_types=6', '-movflags', '+faststart',
         '-f', 'mp4', video_path],
        check=True)


def probe(video_path: str) -> VideoProbe:
    """Return ffprobe's report of the video's first stream, counting its frames by decoding."""
    result = subprocess.run(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_frames',
         '-show_entries',
         'stream=codec_name,width,height,pix_fmt,avg_frame_rate,nb_read_frames,duration',
         '-of', 'json', video_path],
        check=True, stdout=subprocess.PIPE, universal_newlines=True)
    stream = json.loads(result.stdout)['streams'][0]
    return VideoProbe(codec=stream['codec_name'], width=stream['width'],
                      height=stream['height'], pixel_format=stream['pix_fmt'],
                      frame_rate=Fraction(stream['avg_frame_rate']),
                      frames=int(stream['nb_read_frames']),
                      duration=float(stream['duration']))


class VideoCheck(NamedTuple):
    """The decoded stream and the camera and clip it must match."""

    video: VideoProbe
    camera: RenderSettings
    clip: Clip


def check_codec(recording: VideoCheck) -> Optional[str]:
    """Check that the video is H.264."""
    if recording.video.codec != 'h264':
        return f'codec {recording.video.codec}, expected h264'
    return None


def check_dimensions(recording: VideoCheck) -> Optional[str]:
    """Check the image size in pixels against the camera."""
    video, camera = recording.video, recording.camera
    if (video.width, video.height) != (camera.width, camera.height):
        return f'size {video.width}x{video.height}, expected {camera.width}x{camera.height}'
    return None


def check_pixel_format(recording: VideoCheck) -> Optional[str]:
    """Check the pixel format requested from x264."""
    if recording.video.pixel_format != PIXEL_FORMAT:
        return f'pixel format {recording.video.pixel_format}, expected {PIXEL_FORMAT}'
    return None


def check_playback_rate(recording: VideoCheck) -> Optional[str]:
    """Check the stream's frame rate against the camera."""
    if recording.video.frame_rate != Fraction(recording.camera.rate):
        return f'frame rate {recording.video.frame_rate}, expected {recording.camera.rate}'
    return None


def check_frame_count(recording: VideoCheck) -> Optional[str]:
    """Check that ffprobe decoded the expected number of frames."""
    if recording.video.frames != recording.clip.length:
        return f'frames {recording.video.frames}, expected {recording.clip.length}'
    return None


def check_duration(recording: VideoCheck) -> Optional[str]:
    """Check playback duration to within one frame, the video's time resolution."""
    duration = recording.video.duration
    rate = recording.camera.rate
    expected = recording.clip.length / rate
    if not math.isfinite(duration) or abs(duration - expected) > 1.0 / rate:
        return f'duration {duration} s, expected {expected} s'
    return None


VIDEO_CHECKS: List[Callable[[VideoCheck], Optional[str]]] = [
    check_codec,
    check_dimensions,
    check_pixel_format,
    check_playback_rate,
    check_frame_count,
    check_duration,
]


def check_video(video: VideoProbe, camera: RenderSettings, clip: Clip) -> None:
    """Report all the ways the stream differs from the requested video."""
    recording = VideoCheck(video, camera, clip)
    problems = [problem for check in VIDEO_CHECKS if (problem := check(recording))]
    if problems:
        raise ValueError('the video is not as encoded: ' + ', '.join(problems))


def check_decoding(video_path: str) -> None:
    """Decode the whole video and fail at the first error (-xerror)."""
    subprocess.run(['ffmpeg', '-hide_banner', '-v', 'error', '-nostdin', '-xerror',
                    '-i', video_path, '-f', 'null', '-'], check=True)


def run_text(command: List[str], cwd: Optional[str] = None) -> Optional[str]:
    """Return the command's output, without surrounding whitespace, or None if it fails."""
    try:
        result = subprocess.run(command, cwd=cwd, check=True, stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL, universal_newlines=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    return result.stdout.strip()


def read_source_revision() -> Dict[str, Any]:
    """Return the commit of this script's repository, and whether tracked files differ from it.

    Both are None outside a Git checkout, for example in an install space.
    """
    script_dir = os.path.dirname(os.path.realpath(__file__))
    commit = run_text(['git', 'rev-parse', 'HEAD'], cwd=script_dir)
    changes = run_text(['git', '--no-optional-locks', 'status', '--porcelain',
                        '--untracked-files=no'], cwd=script_dir)
    return {'commit': commit, 'modified': None if changes is None else changes != ''}


def read_os_name() -> Optional[str]:
    """Return the operating system's name and version from /etc/os-release."""
    try:
        with open('/etc/os-release') as os_release:
            match = re.search(r'PRETTY_NAME="([^"]*)"', os_release.read())
    except OSError:
        return None
    return match.group(1) if match else None


def read_package_version(package: str) -> Optional[str]:
    """Return the version of the installed Ubuntu package, or None."""
    return run_text(['dpkg-query', '--show', '--showformat', '${Version}', package])


def read_image_software() -> Dict[str, Optional[str]]:
    """Return the versions of the software in the image that made the video."""
    return {
        'os': read_os_name(),
        'ros_distro': os.environ.get('ROS_DISTRO'),
        'gazebo': read_package_version('gazebo11'),
        'mesa': read_package_version('libgl1-mesa-dri'),
        'ffmpeg': read_package_version('ffmpeg'),
    }


def build_video_info(args: argparse.Namespace, drive: Drive, camera: RenderSettings,
                     measured_rate: float, video: VideoProbe) -> Dict[str, Any]:
    """Return the description of the video for its JSON file."""
    drive_sim_time = drive.end.sim_time - drive.start.sim_time
    drive_wall_time = drive.end.wall_time - drive.start.wall_time
    return {
        'description': "The simulation test's commands, driven once more for this video in a "
                       'run of their own, not a recording of the test',
        'model': args.model,
        'source': read_source_revision(),
        'commands': drive.build_commands(),
        'image': read_image_software(),
        'settings': {
            **camera._asdict(),
            'lockstep': args.lockstep,
            'software_rendering': os.environ.get('LIBGL_ALWAYS_SOFTWARE') == '1',
            'pad': drive.pad,
            'encoder': {'codec': 'libx264', 'preset': PRESET, 'crf': CRF},
        },
        'drive': {
            'sim_time': round(drive_sim_time, 3),
            'wall_time': round(drive_wall_time, 3),
            'real_time_factor': round(drive_sim_time / drive_wall_time, 3),
            'frames_per_sim_second': round(measured_rate, 2),
        },
        'video': {
            'file': os.path.basename(args.video),
            'bytes': os.path.getsize(args.video),
            'codec': video.codec,
            'width': video.width,
            'height': video.height,
            'frame_rate': str(video.frame_rate),
            'frames': video.frames,
            'duration': video.duration,
        },
    }


def parse_arguments() -> argparse.Namespace:
    """Return the command line arguments."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--frames', required=True, help="the camera's frames folder")
    parser.add_argument('--drive', required=True, help="drive_for_video.py's JSON file")
    parser.add_argument('--world', required=True, help='the world with the video camera')
    parser.add_argument('--model', required=True, help='the robot model, for the JSON file')
    parser.add_argument('--lockstep', action='store_true',
                        help='Gazebo ran with lockstep, for the JSON file')
    parser.add_argument('--video', required=True, help='where to write the MP4 video')
    parser.add_argument('--info', required=True, help="where to write the video's JSON file")
    return parser.parse_args()


def encode_and_check(frames: SavedFrames, clip: Clip, camera: RenderSettings,
                     video_path: str) -> VideoProbe:
    """Keep the encoded video private until it passes the probe and full decode."""
    with tempfile.TemporaryDirectory(dir=os.path.dirname(video_path)) as folder:
        partial_video = os.path.join(folder, 'video.mp4')
        encode(frames, clip, camera.rate, partial_video)
        video = probe(partial_video)
        check_video(video, camera, clip)
        check_decoding(partial_video)
        os.replace(partial_video, video_path)
    return video


def write_video_info(path: str, info: Dict[str, Any]) -> None:
    """Write the video description alongside the checked MP4."""
    with open(path, 'w') as info_file:
        json.dump(info, info_file, indent=2)
        info_file.write('\n')


def main() -> None:
    """Select the clip, encode and check the video, then write its description."""
    args = parse_arguments()
    drive = read_drive(args.drive)
    camera = read_render_settings(args.world)
    frames = find_frames(args.frames)
    measured_rate = measure_frame_rate(drive)
    check_frame_rate(measured_rate, camera.rate)
    clip = select_clip(drive, camera.rate, frames.total)
    video = encode_and_check(frames, clip, camera, args.video)
    info = build_video_info(args, drive, camera, measured_rate, video)
    write_video_info(args.info, info)
    size = info['video']['bytes']
    print(f'encode_drive_video.py: {args.video}: {video.frames} frames, {video.duration:g} s, '
          f'{size} bytes')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(f'encode_drive_video.py: {error}')

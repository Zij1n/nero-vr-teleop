#!/usr/bin/env python3
"""Export saved NERO episodes into a local LeRobot v3 dataset (30 fps)."""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np


def export(episodes, root, repo_id, allow_timing_gaps=False, append=False):
    from lerobot.configs import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(root)
    if root.exists() and not append:
        raise ValueError(f'Output already exists: {root}; choose a new dataset directory')
    if append and not (root/'meta/info.json').is_file():
        raise ValueError('Appending requires an existing LeRobot dataset')
    if (root/'EXPORT_FAILED.txt').exists():
        raise ValueError('Cannot append to a failed export')
    if append:
        prior_sources = {Path(json.loads(p.read_text()).get('path', '')).name
                         for p in (root/'capture_metadata').glob('*/manifest.json')}
        duplicates = [p.name for p in episodes if p.name in prior_sources]
        if duplicates:
            raise ValueError(f'Episodes already included: {duplicates}')
    manifests = []
    for episode in episodes:
        manifest = json.loads((episode/'manifest.json').read_text())
        if not manifest.get('complete') or manifest.get('frames', 0) < 1:
            raise ValueError(f'{episode}: episode is empty or incomplete')
        if manifest.get('fps') != 30:
            raise ValueError(f'{episode}: expected 30 fps')
        if manifest.get('missed_deadlines') and not allow_timing_gaps:
            raise ValueError(f'{episode}: capture missed deadlines; inspect timing or pass --allow-timing-gaps')
        manifests.append(manifest)
    first = manifests[0]
    for manifest in manifests:
        if (manifest['state_names'], manifest['cameras']) != (first['state_names'], first['cameras']):
            raise ValueError('Episodes have different state/camera schemas')
    names = first['state_names']
    features = {key: {'dtype': 'float32', 'shape': (len(names),), 'names': names}
                for key in ('observation.state', 'action')}
    for spec in first['cameras']:
        features['observation.images.'+spec['name']] = {
            'dtype': 'video', 'shape': (spec['height'], spec['width'], 3),
            'names': ['height', 'width', 'channels']}
    encoding = dict(video_backend='pyav',
        rgb_encoder=RGBEncoderConfig(vcodec='h264', preset='ultrafast', extra_options={'threads': '2'}),
        # Offline export can stage images; no bounded streaming queue may drop frames.
        streaming_encoding=False, image_writer_threads=4)
    if append:
        existing = LeRobotDataset(repo_id, root=root, video_backend='pyav')
        if existing.fps != 30:
            raise ValueError('Existing dataset must use 30 fps')
        actual_features = existing.meta.info['features']
        for key, spec in features.items():
            actual = actual_features.get(key, {})
            if actual.get('dtype') != spec['dtype'] or tuple(actual.get('shape', ())) != spec['shape']:
                raise ValueError(f'Existing dataset feature mismatch: {key}')
            if key in ('action', 'observation.state') and actual.get('names') != names:
                raise ValueError(f'Existing dataset joint ordering mismatch: {key}')
        if {k for k,v in actual_features.items() if v['dtype']=='video'} != {
                k for k,v in features.items() if v['dtype']=='video'}:
            raise ValueError('Existing dataset camera names do not match')
        dataset = LeRobotDataset.resume(repo_id=repo_id, root=root, **encoding)
    else:
        dataset = LeRobotDataset.create(repo_id=repo_id, root=root, fps=30,
            robot_type='nero_bimanual', features=features,
            use_videos=bool(first['cameras']), **encoding)
    first_episode = dataset.num_episodes
    try:
        for episode, manifest in zip(episodes, manifests):
            captures = {s['name']: cv2.VideoCapture(str(episode/(s['name']+'.mp4')))
                        for s in manifest['cameras']}
            count = 0
            try:
                if any(not c.isOpened() for c in captures.values()):
                    raise ValueError(f'{episode}: could not open camera video')
                with (episode/'frames.jsonl').open() as stream:
                    for count, line in enumerate(stream, 1):
                        row = json.loads(line)
                        if row['frame_index'] != count-1:
                            raise ValueError(f'{episode}: nonsequential frame index')
                        frame = {'task': manifest['task']}
                        for key in ('observation.state', 'action'):
                            value = np.asarray(row[key], dtype=np.float32)
                            if value.shape != (len(names),) or not np.isfinite(value).all():
                                raise ValueError(f'{episode}: invalid {key} at frame {count-1}')
                            frame[key] = value
                        for name, capture in captures.items():
                            ok, image = capture.read()
                            if not ok:
                                raise ValueError(f'{episode}: truncated {name} video at frame {count-1}')
                            frame['observation.images.'+name] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                        dataset.add_frame(frame)
                        # Bound the offline PNG queue for long episodes.
                        if count % 120 == 0 and dataset.writer.image_writer is not None:
                            dataset.writer.image_writer.wait_until_done()
                if count != manifest['frames']:
                    raise ValueError(f'{episode}: manifest/frame count mismatch')
                if any(c.read()[0] for c in captures.values()):
                    raise ValueError(f'{episode}: video has more frames than robot data')
                dataset.save_episode()
            finally:
                for capture in captures.values():
                    capture.release()
        dataset.finalize()
        # Preserve actual capture times and provenance alongside the uniform LeRobot grid.
        import shutil
        for index, episode in enumerate(episodes, start=first_episode):
            target = root/'capture_metadata'/f'episode_{index:06d}'
            target.mkdir(parents=True)
            for name in ('manifest.json', 'frames.jsonl'):
                shutil.copy2(episode/name, target/name)
        return root
    except BaseException:
        try:
            dataset.clear_episode_buffer()
            dataset.finalize()
        except Exception:
            pass
        (root/'EXPORT_FAILED.txt').write_text('Export failed. Do not use this partial dataset.\n')
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episodes', type=Path, nargs='+', help='Saved recording directories')
    parser.add_argument('--root', type=Path, required=True, help='New local LeRobot dataset directory')
    parser.add_argument('--repo-id', default='local/nero-teleop')
    parser.add_argument('--append', action='store_true', help='Append new episodes to an existing local dataset')
    parser.add_argument('--allow-timing-gaps', action='store_true',
                        help='Accept missed capture deadlines, retaining actual timing in capture_metadata')
    args = parser.parse_args()
    try:
        print(export(args.episodes, args.root, args.repo_id, args.allow_timing_gaps, args.append))
    except (ValueError, OSError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()

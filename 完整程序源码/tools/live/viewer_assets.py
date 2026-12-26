"""Shared files for live, replay and rebuilt point-cloud viewers."""
from pathlib import Path
import shutil


HERE = Path(__file__).resolve().parent
ASSETS = {
    'index.html': HERE / 'viewer.html',
    'viewer.css': HERE / 'viewer.css',
    'viewer.js': HERE / 'viewer.js',
    'cloud_viewer.js': HERE / 'cloud_viewer.js',
    'timeline_viewer.js': HERE / 'timeline_viewer.js',
    'timeline_state.js': HERE / 'timeline/timeline_state.js',
}


def copy_viewer(output):
    for name, source in ASSETS.items():
        shutil.copy2(source, output / name)

"""Package Webots live samples and map as a standalone offline HTML file."""
import json
from pathlib import Path
import sys

from export_replay import SOURCE, walls


def page(records=None, source=SOURCE):
    template = Path(__file__).with_name('live.html').read_text()
    template = template.replace('/*WALLS*/[]', json.dumps(list(walls(source))))
    if records is None:
        return template
    data = json.dumps(records, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    return template.replace('/*ARCHIVE*/null', data)


def archive(folder):
    with (folder/'display.jsonl').open() as stream:
        records = [json.loads(line) for line in stream]
    if not records:
        raise ValueError('Missing Webots samples')
    out = folder/'replay.html'
    out.write_text(page(records))
    print(f'Replay: {out}')


if __name__ == '__main__':
    for name in sys.argv[1:]:
        archive(Path(name))

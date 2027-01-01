# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
How far from its square's middle a piece landed, from a picture and one
click: no arm, no camera, no port.

chess_mover.py takes the picture from straight above the piece, by itself
after each one it puts on a square (chess_mover.Landings) or when asked
(`look`). A person clicks the piece's middle in it, in the chess app or
in a window (make chess-landed), while the arm moves on or days later. So
all that a click needs is kept beside the picture, in the move's folder:

    0-landed-g6-raw.png      what the camera gave (-raw.yaml: the joints)
    0-landed-g6-click.png    the piece in it, enlarged, its square's edges
                             in green: the one to click in
    0-landed-g6-click.yaml   the camera's place over the board, by the
                             board's corners in that picture; the point of
                             the piece to click; then the answer
    0-landed-g6-marked.png   the click

The answer goes into the move's trial, under `landed`, as `look` has
always written it: the records, the arm's aim and the site read it there.
A move still going has no trial yet. The mover takes the answers given by
then into it at its end (save_trial); `alone` keeps the two apart.
"""

import contextlib
import fcntl
import math
import pathlib

import board_find as bf
import chess_board as cb
import cv2
import numpy as np
import yaml

#: The picture to click in: so many px either way of the piece, so many times larger.
CLICK_HALF, CLICK_SCALE = 100, 3
#: What is clicked of each piece, from straight above: what stands over its foot's middle. A knight's head does
#: not, it leans over one side: of a knight it is the foot itself.
WHERE = {'pawn': 'round head', 'rook': 'round top', 'knight': 'round foot', 'bishop': 'tip', 'queen': 'crown',
         'king': 'top'}
BY_ITS_FOOT = ('knight',)
#: The middle of a round top is seen half its width under it; a flat one's is its own.
FLAT_TOPS = ('rook',)
#: How wide a piece's foot shows, of its base: its rim is rounded (board_find.FOOT_SHARES).
FOOT_SHOWS = 0.9
ASKED, MARKED = '-click.png', '-marked.png'
CORNERS = ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5))       # a square's, from its middle, in squares


# ------------------------------------------------------------------ the picture and the point clicked

def enlarged(px, corner):
    """Pixels of the whole picture as they are in the enlarged one, whose first is `corner`."""
    return (np.asarray(px, float) - corner + 0.5) * CLICK_SCALE - 0.5


def whole(px, corner):
    """Pixels of the enlarged picture as they are in the whole one."""
    return (np.asarray(px, float) + 0.5) / CLICK_SCALE - 0.5 + corner


class CloseUp:
    """The picture round its pixel `at`, enlarged to click in: `to` its pixels from the whole one's, and `back`."""

    def __init__(self, image, at):
        u, v = self.corner = [int(np.clip(round(float(c)) - CLICK_HALF, 0, size - 2 * CLICK_HALF))
                              for c, size in zip(at, image.shape[1::-1])]
        self.image = cv2.resize(image[v:v + 2 * CLICK_HALF, u:u + 2 * CLICK_HALF], None, fx=CLICK_SCALE,
                                fy=CLICK_SCALE, interpolation=cv2.INTER_CUBIC)

    def to(self, px):
        return enlarged(px, self.corner)

    def back(self, px):
        return whole(px, self.corner)


def pixel_on_plane(u, v, k, d, camera_in_frame, point, normal):
    """Where the ray through pixel (u, v) meets a plane, in the frame the camera is given in."""
    ray = cv2.undistortPoints(np.array([[[u, v]]], np.float64), k, d).reshape(2)
    direction = camera_in_frame[:3, :3] @ np.array([ray[0], ray[1], 1.0])
    origin = camera_in_frame[:3, 3]
    t = float((np.asarray(point) - origin) @ normal) / float(direction @ normal)
    return origin + t * direction


def square_off_to(board, square, along_files, along_ranks):
    """The square a point that far from `square`'s centre is on, when not `square` itself:
    its name, or 'off the board'; None when it is on `square`."""
    f0, r0 = cb.parse_square(square)
    step = board.square * 1000
    f, r = f0 + round(along_files / step), r0 + round(along_ranks / step)
    if (f, r) == (f0, r0):
        return None
    return cb.square_name(f, r) if 0 <= f < 8 and 0 <= r < 8 else 'off the board'


def foot_shown(sizes):
    """A piece's foot as it shows from above: how high over the board its rim is, and how wide, m."""
    return bf.FOOT_UP, FOOT_SHOWS * sizes['base_mm'] / 1000


def clicked_of(name, sizes):
    """The round thing of a piece whose middle is clicked (WHERE): how high over the board, and how wide, m."""
    if name in BY_ITS_FOOT:
        return foot_shown(sizes)
    wide = sizes['body_mm'] / 1000
    return sizes['height_mm'] / 1000 - (0.0 if name in FLAT_TOPS else wide / 2), wide


def ring(board, square, camera, corner, clicked_up, up, wide):
    """
    A round thing of the piece, `wide` across and `up` over the board (m), in the enlarged picture: how wide it
    is there, px, and where its middle is from where the piece is clicked, `clicked_up` over the board:
    from_click @ (x, y, 1).
    """
    f, r = cb.parse_square(square)
    about = [(f + a, r + b) for a, b in ((0, 0), (0.3, 0), (0, 0.3), (-0.3, 0), (0, -0.3))]
    clicks, middles = (enlarged(bf.to_pixels([board.point(a, b, h) for a, b in about], *camera)[0], corner)
                       for h in (clicked_up, up))
    from_click = np.linalg.lstsq(np.c_[clicks, np.ones(len(clicks))], middles, rcond=None)[0].T
    middle = board.centre_of(square, up)
    rim = enlarged(bf.to_pixels([middle, middle + board.file_axis * wide / 2], *camera)[0], corner)
    return {'across_px': round(float(2 * np.linalg.norm(rim[1] - rim[0])), 1),
            'from_click': [[round(float(v), 5) for v in row] for row in from_click]}


def ask(view, square, name, sizes):
    """
    The picture to click the piece's middle in (CloseUp), its square's edges drawn: not the square's middle, which
    would draw the click to it. And all a click in it needs (worked_out), plain numbers, to be kept beside it.
    `view`: {'image', 'camera' (its pose in the base frame), 'k', 'd', 'board' (where it is in that picture)}.
    """
    board, camera = view['board'], (view['camera'], view['k'], view['d'])
    up, wide = clicked_of(name, sizes)
    f, r = cb.parse_square(square)
    px, _ = bf.to_pixels([board.point(f + a, r + b) for a, b in CORNERS] + [board.centre_of(square, up)], *camera)
    shown = CloseUp(view['image'], px[4])
    cv2.polylines(shown.image, [shown.to(px[:4]).round().astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
    rings = [ring(board, square, camera, shown.corner, up, up, wide)]
    if name not in BY_ITS_FOOT:
        rings.append(ring(board, square, camera, shown.corner, up, *foot_shown(sizes)))
    return shown, {'square': square, 'piece': name, 'where': WHERE[name], 'piece_height_mm': sizes['height_mm'],
                   'up_mm': round(up * 1000, 2), 'rings': rings, 'corner_px': [int(c) for c in shown.corner],
                   'camera': np.asarray(view['camera'], float).tolist(), 'k': np.asarray(view['k'], float).tolist(),
                   'd': np.ravel(view['d']).astype(float).tolist(), 'board': board.as_record()}


def _geometry(asked):
    """(the board, the camera as board_find.to_pixels takes it, the point clicked were the piece mid-square)."""
    board = cb.Board.from_record(asked)
    camera = tuple(np.array(asked[n], float) for n in ('camera', 'k', 'd'))
    return board, camera, board.centre_of(asked['square'], asked['up_mm'] / 1000)


def worked_out(asked, clicked):
    """
    Where the piece stands, clicked at `clicked` in the enlarged picture, as a trial's `landed` has it; and the
    square it is then on, if that is not the move's (None: it is).
    """
    board, (camera, k, d), middle = _geometry(asked)
    u, v = whole(clicked, asked['corner_px'])
    files, ranks = board.offset_mm(asked['square'], pixel_on_plane(u, v, k, d, camera, middle, board.up))
    return ({'clicked_px': [round(float(u), 1), round(float(v), 1)],
             'offset_mm': {'files': round(files, 1), 'ranks': round(ranks, 1)},
             'off_centre_mm': round(math.hypot(files, ranks), 1)},
            square_off_to(board, asked['square'], files, ranks))


def click_at(asked, offset_mm):
    """Where the click would be were the piece `offset_mm` (toward h, toward 8) from its square's middle."""
    board, camera, middle = _geometry(asked)
    at = middle + (offset_mm[0] * board.file_axis + offset_mm[1] * board.rank_axis) / 1000
    return enlarged(bf.to_pixels([at], *camera)[0][0], asked['corner_px'])


def marked(image, asked, clicked):
    """The picture clicked in, with the click, the piece's rings round it, and the square's middle (green)."""
    def px(at):
        return tuple(int(round(float(c))) for c in at)
    image = image.copy()
    cv2.drawMarker(image, px(click_at(asked, (0.0, 0.0))), (0, 255, 0), cv2.MARKER_CROSS, 24, 1)
    for shown in asked['rings']:
        cv2.circle(image, px(np.array(shown['from_click']) @ (*clicked, 1.0)), int(round(shown['across_px'] / 2)),
                   (255, 200, 0), 2, cv2.LINE_AA)
    cv2.drawMarker(image, px(clicked), (255, 200, 0), cv2.MARKER_CROSS, 12, 2)
    return image


def offered(view, square, letter, sizes, keep=None):
    """
    Where a finder sees the piece's middle, sure by itself, for the person to take with one press: {'offset_mm':
    (toward h, toward 8), 'by': what of it was seen}, or None. `view`: chess_mover.seen_from_above's; `keep`: the
    pixels the gripper's fingers are not over.

    Only what was tried on real pictures with a click to hold it against (2026-12-28 to 12-31): a pawn by its head,
    0.5 and 1.2 mm from the click the two times of five that the finder was sure; the dark king by its foot, 1.4 mm
    from one click and 4.6 from the other, which was on a shiny place beside its top.
    """
    try:
        if letter.lower() == 'p':
            head = bf.find_pawn(view['image'], view['board'], square, sizes, letter == 'p', view['camera'], view['k'],
                                view['d'], keep)
            if head['score'] < bf.PAWN_SURE:
                return None
            return {'offset_mm': [float(v) for v in view['board'].offset_mm(square, head['centre'])], 'by': 'head'}
        if letter == 'k':
            foot = bf.find_foot(view['image'], view['found'], square, sizes, view['by_joints'], view['k'],
                                view['d'], keep)
            return {'offset_mm': foot['off_mm'], 'by': 'foot'}
    except Exception:  # noqa: BLE001, S110  (a help only: a picture without one is clicked as well)
        pass
    return None


# ------------------------------------------------------------------ kept beside the picture

def write_whole(path, text):
    """A record written so that one who reads it meanwhile gets a whole one: as it was, or as it is now."""
    part = path.with_name(f'{path.name}.part')
    part.write_text(text)
    part.replace(path)


def keep(folder, name, shown, asked):
    """The picture to click in and what it needs, in the move's `folder`. Returns the picture's path."""
    picture = pathlib.Path(folder) / f'{name}{ASKED}'
    cv2.imwrite(str(picture), shown.image)
    write_whole(picture.with_suffix('.yaml'), yaml.safe_dump(asked, sort_keys=False))       # last: it says all is there
    return picture


def read(picture):
    """What is kept beside a picture to click in; raises ValueError if it is none, or is gone."""
    picture = pathlib.Path(picture)
    try:
        if not picture.name.endswith(ASKED):
            raise ValueError
        asked = yaml.safe_load(picture.with_suffix('.yaml').read_text())
        if not isinstance(asked, dict) or 'camera' not in asked:
            raise ValueError
        return asked
    except (OSError, ValueError, yaml.YAMLError):
        raise ValueError(f'{picture.name} is no picture of a landing, or not on this computer any more') from None


# ------------------------------------------------------------------ the answer, and the trial it goes to

@contextlib.contextmanager
def alone(out):
    """One writer at a time of what was clicked and of the trials it goes into: the mover at a move's end, the app."""
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'landings.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def put(trial, entry):
    """A landing into a trial's `landed`, in the place of an earlier click in the same picture."""
    landed = trial.get('landed') or []
    again = [n for n, old in enumerate(landed) if old.get('picture') and old['picture'] == entry.get('picture')]
    trial['landed'] = [entry if n in again else old for n, old in enumerate(landed)] + ([] if again else [entry])


def add(path, out, entry):
    """A landing into the trial at `path`, already written."""
    with alone(out):
        _into(path, entry)


def _into(path, entry):
    trial = yaml.safe_load(path.read_text())
    put(trial, entry)
    write_whole(path, yaml.safe_dump(trial, sort_keys=False))


def answer(picture, trials, clicked=None, anyway=False):
    """
    The person's answer to a picture: its piece's middle at `clicked` (px of it), or None, skipped. Kept beside the
    picture, and in its trial (in the folder `trials`) if the move has one yet. Returns what was worked out, with
    'on', the other square the click is on: then nothing is kept, unless `anyway`, it is the piece all the same.
    """
    picture, asked = pathlib.Path(picture), read(picture)
    if clicked is None:
        entry = None
    else:
        size = 2 * CLICK_HALF * CLICK_SCALE
        if not (len(clicked) == 2 and all(math.isfinite(c) and -0.5 <= c <= size for c in clicked)):
            raise ValueError('that is not a place in the picture')
        measured, on = worked_out(asked, clicked)
        if on and not anyway:
            return dict(measured, on=on)
        mark = picture.with_name(picture.name.replace(ASKED, MARKED))
        cv2.imwrite(str(mark), marked(cv2.imread(str(picture)), asked, clicked))
        entry = {'square': asked['square'], 'piece_height_mm': asked['piece_height_mm'], **asked['from'],
                 'picture': cb.plain_path(mark), **measured}
        offer = asked.get('offer')
        if offer and math.dist(offer['at_px'], clicked) < 0.1:
            entry['click'] = f'where the finder saw its {offer["by"]}, and a person agreed'
    with alone(picture.parents[1]):
        asked, path = read(picture), pathlib.Path(trials) / asked['trial']
        if entry and path.exists():
            _into(path, entry)
        asked['answer'] = entry or asked.get('answer') or {'skipped': True}
        write_whole(picture.with_suffix('.yaml'), yaml.safe_dump(asked, sort_keys=False))
    return entry


def save_trial(path, trial, out, folder=None):
    """A move's trial, written by the mover at its end, with the landings in `folder` that were clicked by then."""
    with alone(out):
        for kept in sorted(pathlib.Path(folder).glob(f'*{ASKED[:-4]}.yaml')) if folder else ():
            try:
                entry = read(kept.with_suffix('.png')).get('answer') or {}
            except ValueError:
                continue
            if 'offset_mm' in entry:
                put(trial, entry)
        write_whole(path, yaml.safe_dump(trial, sort_keys=False))


def waiting(out, most=None):
    """The pictures in the moves' folders that nobody has answered, newest first, `most` of them at most."""
    found = []
    for kept in sorted(pathlib.Path(out).glob(f'look-move-*/*{ASKED[:-4]}.yaml'), reverse=True):
        picture = kept.with_suffix('.png')
        try:
            if 'answer' not in read(picture):
                found.append(picture)
        except ValueError:
            continue
        if most is not None and len(found) >= most:
            break
    return found

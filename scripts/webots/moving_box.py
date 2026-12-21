"""Scripted Webots obstacles for the supervisor and offline scoring only."""
MOTIONS = {'crossing': (8., 1.38), 'block': (2., .91)}


def lateral(t, scene):
    start, distance = MOTIONS[scene]
    return -.91 + min(distance, max(0., t-start)*.18)

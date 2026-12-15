"""仅汇总工作区 ebag_tool 已解码的帧，不解析包格式。"""
import json
import sys
from collections import Counter
from ebag_tool.ebag_reader import read_topic_frames


def observe(paths):
    counts = {}
    frames = {}
    hits = {}
    trajectory = {}
    for channel in ('prediction', 'obstacles', 'safety_related_obstacles'):
        topic = '/perception/em/' + channel
        prediction = channel == 'prediction'
        message = 'perception_em_msgs.msg.' + ('PredictionObstacles' if prediction else 'EmObstacles')
        counts[channel] = 0
        frames[channel] = Counter()
        hits[channel] = {}
        for path in paths:
            for frame in read_topic_frames(path, topic, message):
                counts[channel] += 1
                stamp = frame.msg.common_header.timestamp_sec
                if stamp <= 0:
                    raise ValueError('缺少消息时间戳')
                items = frame.msg.prediction_obstacle if prediction else frame.msg.em_obstacle
                seen = set()
                for item in items:
                    oid = (item.perception_obstacle if prediction else item).id
                    seen.add(oid)
                    hits[channel].setdefault(oid, set()).add(stamp)
                    if prediction and any(t.trajectory for t in item.prediction_trajectory):
                        trajectory.setdefault(oid, set()).add(stamp)
                frames[channel].update(seen)
    targets = {}
    for oid in set().union(*hits.values()):
        stamps = trajectory.get(oid, set())
        only = stamps.difference(hits['obstacles'].get(oid, set()), hits['safety_related_obstacles'].get(oid, set()))
        targets[oid] = {**{k: v[oid] for k, v in frames.items()},
                        'trajectory': len(stamps), 'only': len(only),
                        'missing_normal': len(stamps - hits['obstacles'].get(oid, set())),
                        'missing_safety': len(stamps - hits['safety_related_obstacles'].get(oid, set()))}
    return {'counts': counts, 'targets': targets}


if __name__ == '__main__':
    print(json.dumps(observe(sys.argv[1:])))

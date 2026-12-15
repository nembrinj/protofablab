# lidar_person_detection

LiDAR leg detection, used as a library by the `lidar_distance` node of
`adaptive_training_assistance` (it has no node of its own).

- `clustering.py`: `LidarClustering` groups neighbouring scan points
  (closer than 0.15 m, at least 3 points) into clusters; an invalid beam
  splits two clusters.
- `human_classifier.py`: `HumanClassifier` keeps clusters of leg size as
  leg candidates (`find_leg_candidates`) and pairs two legs 0.12–0.65 m
  apart into a person with a distance and a bearing (`find_people`,
  nearest first).

It is a simple geometric heuristic: chair or table legs can look like a
person, so `lidar_distance` keeps only the pair in the camera's direction.

"""features — where landmarks come from (the genealogy's extraction section).

The landmark-based sections (ekf_slam, fastslam) consume ``(id, bearing, range)``
observations with association GIVEN; this section shows where those stable landmark
candidates come from in the first place: density clustering of raw scan points
(DBSCAN), expanded deterministically by point index order so the cluster ids stay
bit-identical across languages."""

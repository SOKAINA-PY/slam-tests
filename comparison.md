| Algorithme | ATE RMSE (m) | ATE max (m) | Erreur finale (m) | ATE (% trajet) | CPU moy. (% d'un coeur) | CPU pic (%) | RAM pic (Mo) |
|---|---|---|---|---|---|---|---|
| Odométrie seule (/odometry/filtered) | 0.300 | 0.714 | 0.660 | 1.85 | n/a | n/a | n/a |
| SLAM Toolbox | 0.014 | 0.049 | 0.010 | 0.09 | 14.7 | 49.7 | 68 |
| Cartographer | 0.076 | 0.156 | 0.076 | 0.47 | 33.3 | 83.9 | 80 |
| RTAB-Map (LiDAR seul) | 0.275 | 0.698 | 0.549 | 1.70 | 45.7 | 112.9 | 212 |
| RTAB-Map | 0.276 | 0.719 | 0.508 | 1.81 | 40.7 | 189.8 | 285 |
| ORB-SLAM3 (RGB-D) | 3.165 | 5.917 | 3.973 | 27.68 | 83.4 | 241.4 | 533 |

Bag utilisé : bag_cam. ATE = erreur de position après alignement rotation+translation sur la vérité terrain.

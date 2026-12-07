# Predictive Reconfiguration Control for Multi-Robot Formation in Cluttered Environments

This repository presents the following article in Python:

Duy-Nam Bui, Manh Duong Phung, Hung Pham Duy, '**Predictive Reconfiguration Control for Multi-Robot Formation in Cluttered Environments**,' *International Journal of Intelligent Robotics and Applications* (Accepted). 
<!-- [[**IEEE** *Xplore*](https://ieeexplore.ieee.org/abstract/document/9732989)] [[Citation](#citation)] -->

## Control digram
<p align='center'><img src='results/diagram.png' alt='' width='100%'/></p>

## Installation
```
git clone git@github.com:duynamrcv/prc.git
cd prc
pip install -r requirement.txt
```

## Demo
Fisrt, generate the obstacle environment:
```
python3 generate_environment.py
```
To run the simulation, choose the control method in `main.py`, then run:
```
python3 main.py
```
The data will be saved in `data` folder. To view animation, please run:
```
python3 animation.py
```

For the comparisons, we implement two approaches named *Adaptive Formation Control (AFC)* and *Predictive Formation Control (PFC)*
## Results
| Scenario 1 | Scenario 2 |
| :---:      |     :---:  |
| <img src='results/results_scen1.gif' alt='' width='100%'/> | <img src='results/results_scen2.gif' alt='' width='100%'/> |

## Citation
```
@ARTICLE{Bui2026,
  author={Bui, Duy-Nam and Phung, Manh Duong and Pham Duy, Hung},
  journal={International Journal of Intelligent Robotics and Applications}, 
  title={Predictive Reconfiguration Control for Multi-Robot Formation in Cluttered Environments}, 
  year={2026},
  volume={},
  number={},
  pages={},
  doi={}}
```
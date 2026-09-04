# Predictive Reconfiguration Control for Multi-Robot Formation in Cluttered Environments

This repository presents the following article in Python:

Duy-Nam Bui, Manh Duong Phung, Hung Pham Duy, "**Predictive Reconfiguration Control for Multi-Robot Formation in Cluttered Environments**," *Submitted*. 
<!-- [[**IEEE** *Xplore*](https://ieeexplore.ieee.org/abstract/document/9732989)] [[Citation](#citation)] -->

## Control digram
<p align="center"><img src="results/diagram.png" alt="" width="100%"/></p>

## Installation
```
git clone git@github.com:duynamrcv/prc.git
cd prc
pip install -r requirement.txt
```

## Demo
The proposed method is in `Proposed` directory. To run the simulation, please run:
```
cd Proposed
python3 main.py
```
The data will be saved in `data.txt` file. To view animation, please run:
```
python3 animation.py
```

For the comparisons, we implement two approaches named *Behavior-based Reconfigation Control (BRC)* and *Predictive Formation Control (PFC)*
## Results
| Scenario 1 | Scenario 2 |
| :---:      |     :---:  |
| <img src="results/results_scen1.gif" alt="" width="100%"/> | <img src="results/results_scen2.gif" alt="" width="100%"/> |
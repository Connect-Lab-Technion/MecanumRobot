# Mecanum Robot

This Github pages is divided in three sections: Moebius robot , Yahboom X3 Robot , Simulation part (on the lab computer).
Please first read the "Final report for the PFCL" pdf.

## Generalized 

A structure for common deployments are outlined `/simulink_deployment`. This structure is characterized by its compatability with both centralized and decentralized implementations of network control algorithms. 

### ROS Message definitions
```
| Estimation
|| Robot_1/pose
|| ...
|| Robot_n/pose

| Sensing 
|| Robot_1
||| Sense_{j_1}/pose
|| ...
|| Robot_n
||| Sense_{j_n}/pose

| Controller
|| Robot_1/vw
|| ...
|| Robot_n/vw
```




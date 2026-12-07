

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.15442127.svg)](https://doi.org/10.5281/zenodo.15442127)

# Implementation of signed distance field based simulations in Autodesk Maya

## Version 1.4
Substantial performance boost in the ROM mapper and the ligament optimisations due to:
1. Automatic vectorisation and differentiation through JAX
2. Just in time (JIT) compilation of SDF evaluation and cost and constraint functions
3. Agressive caching of precomputed values wherever possible to reduce redundant calculations (ROM simulations)
4. Fast optimisation through NLopt with AUGLAG and LD-LBFGS
5. SDF conversion to jax.scipy.interpolate.RegularGridInterpolator() class with linear interpolation (resulting in negligible accuracy loss)
6. Fixed critical bug where non smoothed meshes may have resulted in inaccurate SDF representations

Run times for 1000 random poses on an Apple M2 Pro processor: <br>
Simple collision check (sensu Manafzadeh and Padian, 2018): ~2200 poses per second on a single core <br>
ROMmapper translation optimisation: ~58.45 poses per second on a single core <br>
Ligament path optimisation: ~40-110 ligaments per second on a single core <br>

## ROM simulation
Automated estimation of joint range of motion via optimisation of joint translations using signed distance fields (SDFs). The scripts optimise contact-based positions across a given set of rotational poses for a set of bone meshes. This is an implementation of the [Marai et al., 2006](https://doi.org/10.1109/IEMBS.2006.259742) and [Lee et al. 2023](https://doi.org/10.1098/rspb.2023.1446) approach for Autodesk Maya. It creates SDFs for the proximal and distal bone meshes which are then used to calculate intersections between the meshes and the distance between the bones. The (mobile) joint centre position is estimated, and the distal bone mesh is moved into position for a set of prescribed joint orientations. Only feasible joint position are be keyed/exported. The resulting set of frames represent viable joint positions and orientations.

The multiterm objective function $C_{ROM}$ to optimise the translational joint position for each given joint orientation was implemented as follows:

$$C_{\text{ROM}} = \underbrace{w_0 \left(\bar{d}_{\text{prox}} - d_t \right)^2 + w_1 \left(\bar{d}_{\text{dist}} - d_t \right)^2}_{\text{joint proximity goals}} + \underbrace{w_2 \frac{\sum_{v=1}^{n_{\text{prox}}} \left(d_{\text{prox},v} - \bar{d}_{\text{prox}} \right)^2}{n_{\text{prox}}} + w_3 \frac{\sum_{v=1}^{n_{\text{dist}}} \left(d_{\text{dist},v} - \bar{d}_{\text{dist}} \right)^2}{n_{\text{dist}}}}_{\text{joint congruency goals}} + \underbrace{w_4 \sqrt{t_x^2 + t_y^2 + t_z^2}}_{\text{joint offset regularisation}}$$

subject to the inequality constraint imposed by the proximal and distal SDFs 

$$f_{\text{prox}}(x_v,y_v,z_v ) \geq 0, \qquad f_{\text{dist}}(x_v,y_v,z_v ) \geq 0,$$

where the mean joint proximities are defined as

$$\bar{d}_{\text{prox}} = \frac{\sum_{v=1}^{n_{\text{prox}}} d_{\text{prox},v}}{n_{\text{prox}}}, \qquad \bar{d}_{\text{dist}} = \frac{\sum_{v=1}^{n_{\text{dist}}} d_{\text{dist},v}}{n_{\text{dist}}},$$

$d_v$ is the calculated signed distance for vertex $v$, $n_v$ is the number of vertices of the articular surfaces, $d_t$ is the target joint proximity, $x$, $y$ and $z$ are the Cartesian 3D coordinates of the sample point, $t_x$, $t_y$ and $t_z$ are the translational offsets, and the weights $w_0, \dots, w_4 \geq 0$ are user-defined adjusted on a case-by-case basis to balance joint proximity ($w_0, w_1$), surface congruency ($w_2, w_3$), and translation regularisation ($w_4$) depending on joint morphology. 

Only joint poses where the average intraarticular distance did not exceed the target joint proximity by more than 7% were deemed viable, as the joints would otherwise likely have been disarticulated. The target joint proximity was determined as half the radius of the sphere fitted to the glenoid articular surfaces (which was a close match to the measured average intra-articular distances from the CT scans, yet does not rely on articulated remains), and represents a joint overlap (sensu [Bishop et al. 2023](https://doi.org/10.1111/2041-210X.14016)) of  approximately 0.5. 

Information about how to run the ROM simulations can be found [here](https://github.com/OliverDemuth/MayaSignedDistanceFields/tree/main/ROM).

## Ligament simulation and length calculation
Automated estimation of 3D ligament path wrapping around bone meshes using SDFs.
The scripts calculate the shortest distance of a ligament from origin to insertion wrapping around the bone meshes. This is an implementation of the [Marai et al., 2004](https://doi.org/10.1109/TBME.2004.826606) approach for Autodesk Maya. It creates SDFs for the proximal and distal bone meshes, which are then used to approximate the 3D path of each ligament across them to calculate their shortest path length from origin to insertion while preventing penetration of the bones.

The ligament path was formulated as the following optimisation problem: Find the coordinates of the n-1 points between $p_0$ and $p_n$, so that the Euclidean distance of the path along $p_0,p_1,p_2,\dotsc,p_n$ is minimal while the distance between the path points and the bony obstacles is non-negative. In the initial guess the points were equally spaced along the X-axis (i.e., their distance was constant, and their $y$ and $z$ values were set to 0). Thus the length of the shortest path could be approximated by minimising the squared Euclidean distance only over the $y$ and $z$ coordinates for each point, which was implemented as the following cost function:

$$C_{lig} = \sum_{i=0}^{n-1}\left(\Delta x^2+(y_{i+1}-y_i )^2+(z_{i+1}-z_i )^2\right)$$

subject to the inequality constraint imposed by the proximal and distal SDFs

$$f_{\text{prox}}(x_i,y_i,z_i ) \geq 0, \qquad f_{\text{dist}}(x_i,y_i,z_i ) \geq 0,$$

and the additional inequality constraint to ensure the smoothness of the optimised ligament paths

$$ \theta_{i} = \tan^{-1}\left(\frac{\sqrt{(y_{i+1}-y_i )^2+(z_{i+1}-z_i )^2}}{\Delta x}\right) \leq  \frac{π}{3}$$

implemented in differentiable squared form as

$$(y_{i+1}-y_i )^2+(z_{i+1}-z_i )^2 \leq 3\Delta x^2$$

where $\Delta x = x_{i+1}-x_i = {}^1/_n$ and $i = 0,\dotsc,n-1$. This prevents the ligaments from abruptly changing direction or intersecting the bone meshes between two path points. 

Information about how to run the ligament simulations can be found [here](https://github.com/OliverDemuth/MayaSignedDistanceFields/tree/main/ligaments).

## Installation 
#### Make sure to have the required Python modules installed for Autodesk Maya

[NumPy](https://numpy.org/) (2.4.4)  
[SciPy](https://scipy.org/) (1.17.1)  
[JAX](https://docs.jax.dev/) (0.10.2)  
[NLopt](https://nlopt.readthedocs.io/) (2.11.0)


For **Windows** in the command prompt execute the following 
```
cd C:\Program Files\Autodesk\Maya<VersionNumber>\bin
mayapy -m pip install numpy
mayapy -m pip install scipy
mayapy -m pip install jax
mayapy -m pip install nlopt
```
For **macOS** in the terminal execute the following
```
cd /Applications/Autodesk/maya<VersionNumber>/Maya.app/Contents/bin
sudo ./mayapy -m pip install numpy
sudo ./mayapy -m pip install scipy
sudo ./mayapy -m pip install jax
sudo ./mayapy -m pip install nlopt
```
For more information about managing Python packages with mayapy and pip see [here](https://help.autodesk.com/view/MAYAUL/2025/ENU/?guid=GUID-72A245EC-CDB4-46AB-BEE0-4BBBF9791627).

#### Download the following folders/Python scripts from this repository and save them in a folder on your PC/Mac
```
ROM/
  ROMmapper.py
  runROMmapper.py
  ROMmapperBatch.py
  ROMmapperWrapper.py

ligaments/
  ligamentCalculation.py  
  runLigamentCalculation.py  
  ligamentCalculationBatch.py
  ligamentCalculationWrapper.py
```
###### The Python scripts were written in Python 3 and tested with Python 3.11 and Autodesk Maya 2025

## Citation
If you use this method, please cite this GitHub repository [![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.15442127.svg)](https://doi.org/10.5281/zenodo.15442127) and the following papers:
1. Demuth OE, Hutchinson JR, La Barbera V, Warner SE, Field DJ. 2025. [Soft tissue constraints on joint mobility in the avian shoulder](https://doi.org/10.1242/jeb.250952). J. Exp. Biol. 228(21), jeb250952.
2. Marai GE, Laidlaw DH, Demiralp C, Andrews S, Grimm CM, Crisco JJ. 2004. [Estimating Joint Contact Areas and Ligament Lengths From Bone Kinematics and Surfaces](https://doi.org/10.1109/TBME.2004.826606). IEEE Trans. Biomed. Eng. 51(5), 790–799.
3. Marai GE, Crisco JJ, Laidlaw DH. 2006. [A Kinematics-Based Method For Generating Cartilage Maps and Deformations in the Multi-Articulating Wrist Joint From CT Images](https://doi.org/10.1109/IEMBS.2006.259742). In 2006 International Conference of the IEEE Engineering in Medicine and Biology Society, 2079–2082.
4. Lee ECS, Young NM, Rainbow MJ. 2023. [A comparative approach for characterizing the relationship among morphology, range-of-motion and locomotor behaviour in the primate shoulder](https://doi.org/10.1098/rspb.2023.1446). Proc. Biol. Sci. 290(2009), 20231446.

Please also cite the relevant Python modules and algorithms:

5. Virtanen P, Gommers R, Oliphant TE, Haberland M, Reddy T, Cournapeau D, Burovski E, Peterson P, Weckesser W, Bright J, et al. 2020. [SciPy 1.0: fundamental algorithms for scientific computing in Python](https://doi.org/10.1038/s41592-019-0686-2). Nat. Methods 17, 261–272.
6. Harris CR, Millman KJ, van der Walt, SJ, Gommers R, Virtanen P, Cournapeau D, Wieser E, Taylor J, Berg S, Smith NJ, et al. 2020. [Array programming with NumPy](https://doi.org/10.1038/s41586-020-2649-2). Nature 585, 357-362. 
7. Johnson SG, The NLopt nonlinear-optimization package, http://github.com/stevengj/nlopt 
8. Conn AR, Gould NIM, Toint P. 1991. [A Globally Convergent Augmented Lagrangian Algorithm for Optimization with General Constraints and Simple Bounds](https://doi.org/10.1137/0728030). SIAM J. Numer. Anal. 28, 545-572.
9. Birgin EG, Martínez JM. 2008. [Improving ultimate convergence of an augmented Lagrangian method](https://doi.org/10.1080/10556780701577730). Optim. Methods Softw. 23(2), 177–195. 
10. Liu DC, Nocedal J. 1989. [On the limited memory BFGS method for large scale optimization](https://doi.org/10.1007/BF01589116). Math. Program. 45, 503–528. 



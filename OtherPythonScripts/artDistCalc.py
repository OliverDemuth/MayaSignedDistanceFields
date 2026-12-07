#	artDistCalc.py
#
#	This script calculates the articular distance(s) within a joint capsule for one
#	or multiple joint orientations. The disal mesh is represented as a signed
#	distance field (SDF) to measure the relative distances of the proximal articular 
#	surface vertices. The overlap between the articular surfaces is defined as the
#	proportion of the articular distances that remain below the target threshold.
#	Target threshold is defined as 1/2 radius of the fitted sphere to the proximal
#	articular surface.
#
#	Written by Oliver Demuth
#	Last updated 07.12.2026 - Oliver Demuth
#
#
#	IMPORTANT notes:
#		
#	(1) Rename the strings in the user-defined variables below according to the 
#	    objects in your Maya scene and set the other attributes accordingly.
#	(2) Meshes need realtively uniform face areas, otherwise large faces might skew 
#	    vertex normals in their direction. It is, therefore, important to extrude 
#	    edges around large faces prior to closing the hole at edges with otherwise 
#	    acute angles to circumvent this issue, e.g., if meshes have been cut to 
#	    reduce polycount, prior to executing the Python script.
#	(3) This script requires several modules for Python (see README files). Make sure
#	    to have the following external modules installed for the mayapy application:
#
#		- 'numpy' 	NumPy:		https://numpy.org/about/
#		- 'jax' 	JAX: 		https://docs.jax.dev/
#
#
#	    For further information regarding them, please check the website(s) referenced 
#	    above.
#	(4) To execute this script copy and paste it into the Python Script Editor in Maya,
#	    adjust the user-defined variables below and hit run.


#################################################
# ========== user-defined variables  ========== #
#################################################


jointName = 'myJoint' 			# specify according to the joint centre in the Maya scene (i.e. the name of a locator or joint; e.g. 'myJoint' if following the ROM mapping protocol of Manafzadeh & Padian 2018)
mesh = 'dist_mesh'				# specify according to meshes in the Maya scene (i.e., distal/reference mesh; e.g., humerus)
artSurfMesh = 'prox_art_surf'	# specify according to meshes in the Maya scene (i.e., proximal articular surface mesh; e.g., glenoid articular surface)
referenceShape = 'sphere'		# fitted shape to proximal articular surfaces
gridSubdiv = 100				# integer value for the subdivision of the cube (i.e., number of grid points per axis; e.g., 20 will result in a cube grid with 21 x 21 x 21 grid points)
gridScale = 1 					# scale factor for the cubic grid dimensions
StartFrame = None 				# Integer value to specify the start frame. If all frames are to be keyed from the beginning (Frame 1) set to standard value: None or 1.
FrameInterval = None			# Integer value to specify number of frames to be keyed. If all frames are to be keyed set to standard value: None
debug = 0 						# Integer value to specify whether signed distance field calculations should be skipped (0 = false, 1 = true)


# ========== load modules ==========

import os

os.environ["JAX_ENABLE_X64"] = "True"
os.environ["JAX_PLATFORMS"] = "cpu" 

import maya.api.OpenMaya as om
import numpy as np
import jax
import time


#################################################
# ==========     functions below     ========== #
#################################################


# ========== get dag path function ==========

def dagObjFromName(name):

	# Input variables:
	#	name = string representing object name
	# ======================================== #
	
	sel = om.MSelectionList()
	sel.add(name)

	return sel.getDependNode(0), sel.getDagPath(0)


# ========== get mean distance from center ==========

def meanRad(mesh):

	# Input variables:
	#	mesh = name of the mesh in scene
	# ======================================== #

	# get dag paths

	dag = dagObjFromName(mesh)[1]
	shape = dag.extendToShape()

	# get mesh object

	fnMesh = om.MFnMesh(shape)
	vertices = np.array(fnMesh.getPoints(4))

	# substract center position from vertices and return mean distance

	return np.linalg.norm((vertices - vertices.mean(axis = 0)), axis = 1).mean()


# ========== get vertices position in reference frame ==========

def relVtcPos(mesh, rotMat):

	# Input variables:
	#	mesh = name of the mesh for which the signed distance field is calculated
	#	rotMat = transformation matrix of parent (joint) of the mesh
	# ======================================== #

	# get dag paths

	dag = dagObjFromName(mesh)[1]

	# get vertices in global coordinate system

	vertices = np.array(om.MFnMesh(dag).getPoints(4)) # get world position of all vertices (om.MSpace.kWorld = 4)

	return vertices @ np.linalg.inv(rotMat) # calculate new coordinates and return 3D array


# ========== signed distance field per mesh function ==========

def sigDistMesh(mesh, rotMat, subdivision, gridScale):

	# Input variables:
	#   mesh = name of the mesh for which the signed distance field is calculated
	#   rotMat = transformation matrix of parent (joint) of the mesh
	#   subdivision = number of elements per axis (e.g., 20 will result in a cube grid with 21 x 21 x 21 grid points)
	#   gridScale = scale factor for the cubic grid dimensions
	# ======================================== #

	# get dag paths

	dag = dagObjFromName(mesh)[1]

	# create MObject

	shape = dag.extendToShape()
	mObj = shape.node()

	# create clean copy of mesh

	fnMesh = om.MFnMesh(shape)
	tempMesh = om.MFnMeshData().create()
	fnMesh.copy(mObj,tempMesh)
	tempFnMesh = om.MFnMesh(tempMesh)

	# get edges

	tempFnMesh.unlockVertexNormals(om.MIntArray())
	numEdges = tempFnMesh.numEdges
	edgeIdcs = om.MIntArray(range(numEdges))

	# smooth all edges

	tempFnMesh.setEdgeSmoothings(edgeIdcs, [True] * numEdges)
	tempFnMesh.cleanupEdgeSmoothing()
	tempFnMesh.updateSurface()

	# get the meshs transformation matrix

	meshMat = dag.inclusiveMatrix()
	meshMatInv = np.array(meshMat.inverse()).reshape(4,4)

	# create the intersector

	polyIntersect = om.MMeshIntersector()
	polyIntersect.create(tempMesh, meshMat) # apply intersector on clean copy
	get_closest_point = polyIntersect.getClosestPoint
	ptON = om.MPointOnMesh()

	# create 3D grid

	elements = np.linspace(-gridScale, gridScale, num = subdivision + 1, endpoint = True, dtype = np.float64)
	X, Y, Z = np.meshgrid(elements, elements, elements, indexing = 'ij')
	points = np.vstack((X.ravel(), Y.ravel(), Z.ravel(), np.ones(X.size))).T

	# calculate position of vertices relative to cubic grid

	gridWsPos = points @ rotMat
	gridWSArr = gridWsPos[:,0:3]

	# go through grid points and calculate signed distance for each of them

	P = np.zeros(points.shape)
	N = np.zeros((X.size,3))
	ptRel = om.MPoint()

	# set up progress bar

	cmds.progressWindow(title = 'Calculating signed distance field...',
						progress = 1,
						status = 'Processing point {0} of {1} points'.format(1,X.size),
						isInterruptable = True,
						max = X.size)

	for i, gridPoint in enumerate(gridWSArr):
		ptRel.x, ptRel.y, ptRel.z = gridPoint # extract coordinates from gridPoint and feed into preallocated MPoint
		ptON = get_closest_point(ptRel) # get point on mesh
		P[i,:] = ptON.point # point on mesh coordinates in mesh coordinate system
		N[i,:] = ptON.normal # normal at point on mesh

		# log progress

		cmds.progressWindow(edit = True, progress = i + 1, status = 'Processing point {0} of {1} points'.format(i + 1, X.size))

	# close progress window when done

	cmds.progressWindow(edit = True, endProgress = True)

	# get vectors from gridPoints to their closest points on mesh

	diff = (gridWsPos @ meshMatInv)[:,0:3] - P[:,0:3]

	# get length of vectors (distance)

	dist = np.sqrt(np.einsum('ij,ij->i', diff, diff))
	dist_safe = np.where(dist == 0.0, 1e-8, dist)

	# get the vectors' directions from gridPoints to points on mesh

	normDiff = diff / dist_safe.reshape(-1,1) # direction of point relative to cubic grid

	# calculate dot product between the normal at ptON and vector to check if point is inside or outside of mesh

	dot = np.sum(N * normDiff, axis = 1)

	# get sign for distance from dot product

	signDist = (dist_safe * np.sign(dot)).reshape(subdivision + 1, subdivision + 1, subdivision + 1)

	# convert signed distance array into cubic grid format

	return jax.scipy.interpolate.RegularGridInterpolator((elements, elements, elements), signDist, method = 'linear', fill_value = -1.0) # grid will be initialised in its relative coordinate system from scaled [-size,-size,-size] to [size,size,size]


# ========== just in time compilation of evaluate SDF function ==========

@jax.jit
def eval_SDF(SDF,points):
	return SDF(points)


#################################################
# ==========    main script below    ========== #
#################################################


# ========================================

# set time to 1 or to start frame

if StartFrame == None:
	minKeys = 1
else: 
	minKeys = StartFrame

# get total number of keyed frames from 'jointName'

attributes = ["translateX","translateY","translateZ","rotateX","rotateY","rotateZ"]
maxFrames = 0

for attr in attributes:
	attr_node = om.MSelectionList().add(f"{jointName}_{attr}").getDependNode(0)
	attr_curve = oma.MFnAnimCurve(attr_node)
	maxFrames = max(maxFrames,attr_curve.numKeys)

# set frame interval to be tested

if FrameInterval is None or (minFrames + FrameInterval) > maxFrames:
	keyframes = maxFrames
	keyDiff = keyframes - minFrames + 1
else:
	keyframes = minFrames + FrameInterval
	keyDiff = keyframes - minFrames

if keyDiff <= 0:
	keyDiff = 1

# get dag path of joint

jDag = dagObjFromName(jointName)[1]

start = time.time()

var_exists = False

refRad = meanRad(referenceShape)
gridSize = refRad * 10 

if debug == 1:

	# check if distance fields have already been calculated

	try:
		SDF
	except NameError:
		var_exists = False
	else:
		var_exists = True # signed distance field already calculated, no need to do it again

else:
	var_exists = False

if not var_exists:
	# calculate signed distance fields

	print('Calculating signed distance field...')

	oma.MAnimControl.setCurrentTime(om.MTime(0)) # set fast time

	# reset transformations

	eyeMat = om.MTransformationMatrix(om.MMatrix(np.eye(4)))
	om.MFnTransform(jDag).setTransformation(eyeMat)

	# only need to calculate one signed distance field (dist mesh)

	SDF = sigDistMesh(mesh, np.array(jDag.exclusiveMatrix()).reshape(4,4), gridSubdiv, gridSize)

	# calculate relative position of articular surfaces

	vtxArr = relVtcPos(artSurfMesh,np.array(jDag.inclusiveMatrix()).reshape(4,4))

mid = time.time()

if not var_exists:
	print('Signed distance fields calculated in {0:.3f} seconds!'.format(mid - start))
else:
	print('Signed distance fields succesfully loaded in {0:.3f} seconds!'.format(mid - start))

print('Calculating articular distances...')

# preallocate variables

threshold = refRad/2
avgDistArr = np.empty(keyDiff)
overlapArr = np.empty(keyDiff)

# get context 

mPlug = om.MFnDependencyNode(jDag.node()).findPlug('dagLocalMatrix', False)
time_obj = om.MTime(0, 6)

# calculate articular distances across all frames

cmds.progressWindow(title = 'Calculating articular distances...',
					progress = 1,
					status = 'Processing frame {0} of {1} frames'.format(1,keyDiff),
					isInterruptable = True,
					max = keyDiff)

for i in range(keyDiff):
	
	# get relative matrix 

	time_obj.value = float(minFrames + i)
	ctx = om.MDGContext(time_obj)
	mat = np.array(om.MFnMatrixData(mPlug.asMObject(ctx)).matrix(), dtype = np.float64).reshape(4,4)

	# get signed distances

	signDist = eval_SDF(SDF, (vtxArr @ mat)[:,0:3])
	signDist = signDist[signDist != -1]
	avgDistArr[i] = signDist.mean()
	overlapArr[i] = (signDist < threshold).mean()

	# log progress

	cmds.progressWindow(edit = True, progress = minFrames + i + 1, status = 'Processing frame {0} of {1} frames'.format(minFrames + i + 1, keyDiff))

# close progress window when done

cmds.progressWindow(edit = True, endProgress = True)
end = time.time()

# best fit so far is 1/2 of glenoid sphere radius, which gives an overlap (sensu Bishop et al. 2023) of just approximately 0.5 and is almost equal to average distance for CT scan positions
# alternative with 2/3 of ellipsoid mean raduis gets close with overlap of 0.46 and difference to average distance of -0.12

print('max average dist: ', avgDistArr.max())
print('min average dist: ', avgDistArr.min())
print('overlap: ', overlapArr.mean())
print('average dist: ',avgDistArr.mean())
print('threshold: ', threshold)
print('reference shape radius : ',meanRad(referenceShape))

print('Articular distances calculated in {0:.3f} seconds!'.format((end - mid)))

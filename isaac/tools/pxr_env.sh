# source inside isaac-sim-620: plain /isaac-sim/kit/python/bin/python3 with Isaac's USD (pxr + PhysxSchema), numpy and
# warp, without starting Kit.   source tools/pxr_env.sh; $PXR_PY tools/extract_scanband.py ...
_U=$(ls -d /isaac-sim/extscache/omni.usd.libs-* | head -1)
_P=$(ls -d /isaac-sim/extscache/omni.usd.schema.physx-* | head -1)
_W=$(ls -d /isaac-sim/extscache/omni.warp.core-* | head -1)
_N=$(ls -d /isaac-sim/extscache/omni.kit.pip_archive-*/pip_prebundle | head -1)  # numpy
export PYTHONPATH=$_U:$_W:$_N${PYTHONPATH:+:$PYTHONPATH}
export ISF_PXR_EXTRA=$_P   # scripts append $ISF_PXR_EXTRA/pxr to pxr.__path__ (PhysxSchema)
export LD_LIBRARY_PATH=$_U/bin:$_P/bin${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export PXR_PLUGINPATH_NAME=$_P/plugins/PhysxSchema/resources:$_P/plugins/PhysxSchemaAddition/resources${PXR_PLUGINPATH_NAME:+:$PXR_PLUGINPATH_NAME}
export PXR_PY=/isaac-sim/kit/python/bin/python3
unset _U _W _N _P

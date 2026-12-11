"""OpenSim backend: human adapter, IR emitter, coupling analysis and exo kinematics fit.

    human.py       HumanSnapshot of a .osim, body-size scaling
    emitter.py     ExoIR -> OpenSim components
    contact.py     sampled SmoothSphereHalfSpaceForce law (pad preload, fit energy)
    analysis.py    coupling loads (format of exo_builder.analysis)
    kinematics.py  exo coordinates from a human motion (minimum coupling energy)
"""

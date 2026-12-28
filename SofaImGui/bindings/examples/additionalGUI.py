"""
A window of the ImGui GUI written in Python.

Run with:  runSofa -g imgui additionalGUI.py
The window "Beam controls" can be shown from the "Windows" menu of the GUI.
"""
import numpy as np

import Sofa
import Sofa.Simulation
import SofaImGui
from SofaImGui import imgui


class BeamControls(SofaImGui.AdditionalGUI):

    def __init__(self, tip):
        self.tip = tip  # MechanicalObject of the beam: its last point is the free end
        self.history = np.zeros(200, dtype=np.float32)
        self.historyOffset = 0
        self.lastTime = -1.0
        self.note = "Edit me"

    def getWindowName(self):
        return "Beam controls"

    def doDraw(self, root):
        time = root.time.value
        imgui.text(f"Time: {time:.3f} s")
        imgui.same_line()
        imgui.text_disabled(f"(dt = {root.dt.value} s)")

        imgui.separator_text("Parameters")
        gravity = list(root.gravity.value)
        changed, gravity[1] = imgui.slider_float("Gravity Y", gravity[1], -30.0, 30.0, "%.1f m/s²")
        if changed:
            root.gravity.value = gravity

        changed, dt = imgui.drag_float("Time step", root.dt.value, 0.001, 0.001, 0.1, "%.3f")
        if changed:
            root.dt.value = dt

        if imgui.button("Reset simulation"):
            Sofa.Simulation.reset(root)
            self.history[:] = 0

        imgui.separator_text("Tip position")
        # Read at each frame: the positions are only known once the scene is initialized (after createScene)
        tipPosition = self.tip.position.value[-1]
        if time != self.lastTime:   # one sample per simulation step, not per frame
            self.lastTime = time
            self.history[self.historyOffset] = tipPosition[1]
            self.historyOffset = (self.historyOffset + 1) % len(self.history)

        if imgui.begin_table("tip", 3, imgui.TableFlags_.borders | imgui.TableFlags_.row_bg):
            for label in ("x", "y", "z"):
                imgui.table_setup_column(label)
            imgui.table_headers_row()
            imgui.table_next_row()
            for value in tipPosition:
                imgui.table_next_column()
                imgui.text(f"{value:.4f}")
            imgui.end_table()

        imgui.plot_lines("##tipY", self.history, self.historyOffset, "tip y", graph_size=(-1, 80))

        if imgui.collapsing_header("Notes"):
            _, self.note = imgui.input_text_multiline("##notes", self.note, (-1, 60))


def createScene(root):
    root.addObject('RequiredPlugin', pluginName=['Sofa.Component.Constraint.Projective',
                                                 'Sofa.Component.Engine.Select',
                                                 'Sofa.Component.IntegrationScheme.Backward',
                                                 'Sofa.Component.LinearSolver.Iterative',
                                                 'Sofa.Component.Mass',
                                                 'Sofa.Component.SolidMechanics.FEM.Elastic',
                                                 'Sofa.Component.StateContainer',
                                                 'Sofa.Component.Topology.Container.Grid',
                                                 'Sofa.Component.Visual'])

    root.gravity = [0, -9.81, 0]
    root.dt = 0.02

    root.addObject("DefaultAnimationLoop")
    root.addObject("VisualStyle", displayFlags="showBehaviorModels showForceFields")

    beam = root.addChild("Beam")
    beam.addObject("EulerImplicitIntegrationScheme", rayleighStiffness=0.1, rayleighMass=0.1)
    beam.addObject("CGLinearSolver", iterations=50, tolerance=1e-9, threshold=1e-9)
    beam.addObject("RegularGridTopology", name="grid", n=[11, 3, 3], min=[0, 0, 0], max=[10, 1, 1])
    tip = beam.addObject("MechanicalObject", name="dofs")
    beam.addObject("UniformMass", totalMass=5.0)
    beam.addObject("CorotationalFEMForceField", name="FEM", template="Vec3,Hexahedron", youngModulus=20000, poissonRatio=0.3)
    beam.addObject("BoxROI", name="fixed", box=[-0.1, -0.1, -0.1, 0.1, 1.1, 1.1])
    beam.addObject("FixedProjectiveConstraint", indices="@fixed.indices")
    beam.addObject("VonMisesStress", template="Vec3,Hexahedron", name="stress", topology="@grid", stressEvaluator="@FEM",
        colorMap="green yellow orange red purple #221C35", showEdges=True, elementSpace=0, lighting=False)

    SofaImGui.registerAdditionalGUI(BeamControls(tip))

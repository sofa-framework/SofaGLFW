/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU General Public License as published by the Free  *
* Software Foundation; either version 2 of the License, or (at your option)   *
* any later version.                                                          *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for    *
* more details.                                                               *
*                                                                             *
* You should have received a copy of the GNU General Public License along     *
* with this program. If not, see <http://www.gnu.org/licenses/>.              *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include "Binding_AdditionalGUI.h"
#include "ImGuiFrameGuard.h"

#include <SofaImGui/guis/AdditionalGUIRegistry.h>
#include <SofaPython3/PythonEnvironment.h>
#include <SofaPython3/PythonFactory.h>
#include <sofa/simulation/SceneLoaderFactory.h>
#include <sofa/helper/logging/Messaging.h>

#include <imgui.h>
#include <imgui_internal.h>

namespace py = pybind11;

namespace sofaimgui::python3
{

using sofapython3::PythonEnvironment;

PythonAdditionalGUI::PythonAdditionalGUI(py::object gui, std::string windowName, std::string windowIcon)
    : m_gui(std::move(gui))
    , m_windowName(std::move(windowName))
    , m_windowIcon(std::move(windowIcon))
{
}

PythonAdditionalGUI::~PythonAdditionalGUI()
{
    if (Py_IsInitialized())
    {
        PythonEnvironment::gil acquire;
        m_gui = py::object();
    }
    else
    {
        // The interpreter is finalized: the object cannot be released anymore
        m_gui.release();
    }
}

std::string PythonAdditionalGUI::getWindowName() const
{
    return m_windowName;
}

std::string PythonAdditionalGUI::getWindowIcon() const
{
    return m_windowIcon.empty() ? BaseAdditionalGUI::getWindowIcon() : m_windowIcon;
}

void PythonAdditionalGUI::doDraw(sofa::core::sptr<sofa::simulation::Node> groot)
{
    ImGuiContext& g = *ImGui::GetCurrentContext();

    ImGuiErrorRecoveryState recoveryState;
    ImGui::ErrorRecoveryStoreState(&recoveryState);

    std::string error;
    {
        DrawingPythonGUIScope drawingScope;
        PythonEnvironment::gil acquire;
        try
        {
            py::object root = groot ? sofapython3::PythonFactory::toPython(groot.get()) : py::none();
            m_gui.attr("doDraw")(root);
        }
        catch (const py::error_already_set& e)
        {
            error = e.what();
        }
        catch (const std::exception& e)
        {
            error = e.what();
        }
    }

    // The Python code may leave the ImGui stacks unbalanced (exception, missing end_xxx() or pop_xxx() call):
    // they are recovered, so that this window can be ended and the next ones are not affected.
    ImGuiIO& io = ImGui::GetIO();
    const bool enableAssert = io.ConfigErrorRecoveryEnableAssert;
    io.ConfigErrorRecoveryEnableAssert = false;
    ImGui::ErrorRecoveryTryToRecoverState(&recoveryState);
    io.ConfigErrorRecoveryEnableAssert = enableAssert;

    if (g.CurrentWindowStack.Size < recoveryState.SizeOfWindowStack)
    {
        // The Python code ended this window (extra call to end()): it is begun again, so that the End() call of
        // BaseAdditionalGUI::draw ends it, and not its parent
        if (error.empty())
        {
            error = "end() was called once too often";
        }
        const auto label = getWindowIcon() + "  " + getWindowName();
        ImGui::Begin(label.c_str());
    }

    if (!error.empty())
    {
        ImGui::PushTextWrapPos(0.f);
        ImGui::TextColored(ImVec4(1.f, 0.35f, 0.35f, 1.f), "Python error in doDraw:\n%s", error.c_str());
        ImGui::PopTextWrapPos();

        // Logged once, and not each frame
        if (error != m_lastError)
        {
            msg_error("SofaImGui") << "Python error in doDraw of the GUI \"" << m_windowName << "\": " << error;
        }
    }
    m_lastError = error;
}

namespace
{

std::vector<std::shared_ptr<PythonAdditionalGUI>> getPythonGUIs()
{
    std::vector<std::shared_ptr<PythonAdditionalGUI>> pythonGUIs;
    for (const auto& gui : guis::MainAdditionGUIRegistry::getAllGUIs())
    {
        if (auto pythonGUI = std::dynamic_pointer_cast<PythonAdditionalGUI>(gui))
        {
            pythonGUIs.push_back(std::move(pythonGUI));
        }
    }
    return pythonGUIs;
}

std::shared_ptr<guis::BaseAdditionalGUI> findGUIByName(const std::string& windowName)
{
    for (const auto& gui : guis::MainAdditionGUIRegistry::getAllGUIs())
    {
        if (gui->getWindowName() == windowName)
        {
            return gui;
        }
    }
    return nullptr;
}

void unregisterAllPythonGUIs()
{
    for (const auto& gui : getPythonGUIs())
    {
        guis::MainAdditionGUIRegistry::unregisterAdditionalGUI(gui.get());
    }
}

/// The GUIs written in Python belong to the scene which registered them: they are unregistered when a scene is loaded
struct UnregisterPythonGUIsOnSceneLoading : public sofa::simulation::SceneLoader::Listener
{
    void rightBeforeLoadingScene(sofa::simulation::SceneLoader*) override { unregisterAllPythonGUIs(); }
    void rightBeforeReloadingScene(sofa::simulation::SceneLoader*) override { unregisterAllPythonGUIs(); }
};

std::string getWindowName(const py::object& gui)
{
    if (!py::hasattr(gui, "getWindowName") || !py::hasattr(gui, "doDraw"))
    {
        throw py::type_error("An additional GUI must implement the methods getWindowName() and doDraw(root)");
    }
    auto name = gui.attr("getWindowName")().cast<std::string>();
    if (name.empty())
    {
        throw py::value_error("The window name of an additional GUI cannot be empty");
    }
    return name;
}

void registerAdditionalGUI(const py::object& gui)
{
    const std::string windowName = getWindowName(gui);
    std::string windowIcon;
    if (py::hasattr(gui, "getWindowIcon"))
    {
        windowIcon = gui.attr("getWindowIcon")().cast<std::string>();
    }

    // A GUI with the same name, registered from Python, is replaced (e.g. when a script is run again).
    if (const auto existing = findGUIByName(windowName))
    {
        if (!std::dynamic_pointer_cast<PythonAdditionalGUI>(existing))
        {
            throw py::value_error("A GUI named \"" + windowName + "\" is already registered by a C++ plugin");
        }
        guis::MainAdditionGUIRegistry::unregisterAdditionalGUI(existing.get());
    }

    guis::MainAdditionGUIRegistry::registerAdditionalGUI(
        std::make_shared<PythonAdditionalGUI>(gui, windowName, windowIcon));
}

bool unregisterAdditionalGUI(const py::object& guiOrName)
{
    if (py::isinstance<py::str>(guiOrName))
    {
        const auto gui = findGUIByName(guiOrName.cast<std::string>());
        if (gui && std::dynamic_pointer_cast<PythonAdditionalGUI>(gui))
        {
            return guis::MainAdditionGUIRegistry::unregisterAdditionalGUI(gui.get());
        }
        return false;
    }
    for (const auto& gui : getPythonGUIs())
    {
        if (gui->getPythonObject().is(guiOrName))
        {
            return guis::MainAdditionGUIRegistry::unregisterAdditionalGUI(gui.get());
        }
    }
    return false;
}

} // namespace

void moduleAddAdditionalGUI(py::module_& m)
{
    // Never destroyed: SceneLoader keeps a pointer to it
    static auto* sceneLoadingListener = []
    {
        auto* listener = new UnregisterPythonGUIsOnSceneLoading();
        sofa::simulation::SceneLoader::addListener(listener);
        return listener;
    }();
    SOFA_UNUSED(sceneLoadingListener);

    // The Python objects are released while the interpreter is alive, and not when the registry is destroyed
    py::module_::import("atexit").attr("register")(py::cpp_function([] { unregisterAllPythonGUIs(); }));

    py::exec(R"(
class AdditionalGUI:
    """
    Base class of a window of the ImGui GUI, written in Python.

    Override getWindowName() and doDraw(root), then register an instance with SofaImGui.registerAdditionalGUI().
    The window can be shown from the "Windows" menu of the GUI.
    """

    def getWindowName(self) -> str:
        """The title of the window. It identifies the window: it must be unique and constant."""
        raise NotImplementedError("getWindowName() must be overridden")

    def getWindowIcon(self) -> str:
        """An icon displayed before the title (a character of the Font Awesome font). Empty for the default icon."""
        return ""

    def doDraw(self, root):
        """Called at each frame to draw the content of the window with the functions of SofaImGui.imgui.

        root: the root node of the simulation (Sofa.Core.Node)
        """
        raise NotImplementedError("doDraw(root) must be overridden")
)", m.attr("__dict__"));
    m.attr("AdditionalGUI").attr("__module__") = m.attr("__name__");

    m.def("registerAdditionalGUI", &registerAdditionalGUI, py::arg("gui"),
        R"(Registers a window of the ImGui GUI written in Python.

gui: an object implementing getWindowName() -> str, doDraw(root) and optionally getWindowIcon() -> str,
     for example an instance of a class derived from SofaImGui.AdditionalGUI.
     The window name and the icon are read once, at registration.

A GUI registered from Python with the same window name is replaced.
The GUIs registered from Python are unregistered when a scene is loaded or reloaded: register them in createScene.)");

    m.def("unregisterAdditionalGUI", &unregisterAdditionalGUI, py::arg("gui"),
        R"(Unregisters a window registered with registerAdditionalGUI(), given the object or its window name.
Returns True if it was registered.)");

    m.def("getAdditionalGUIs", []
    {
        py::list guis;
        for (const auto& gui : getPythonGUIs())
        {
            guis.append(gui->getPythonObject());
        }
        return guis;
    }, "Returns the windows registered from Python");
}

} // namespace sofaimgui::python3

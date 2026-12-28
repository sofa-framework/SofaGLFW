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
#pragma once

#include <stdexcept>

namespace sofaimgui::python3
{

/// True while a Python additional GUI is drawn, on the thread which draws it
inline bool& drawingPythonGUIFlag()
{
    static thread_local bool isDrawing = false;
    return isDrawing;
}

inline bool isDrawingPythonGUI()
{
    return drawingPythonGUIFlag();
}

/// RAII: marks the scope where a Python additional GUI is drawn
class DrawingPythonGUIScope
{
public:
    DrawingPythonGUIScope() : m_previous(drawingPythonGUIFlag()) { drawingPythonGUIFlag() = true; }
    ~DrawingPythonGUIScope() { drawingPythonGUIFlag() = m_previous; }
    DrawingPythonGUIScope(const DrawingPythonGUIScope&) = delete;
    DrawingPythonGUIScope& operator=(const DrawingPythonGUIScope&) = delete;
private:
    bool m_previous;
};

/**
 * Guard of the bound ImGui functions (py::call_guard): they can only be called while ImGui is drawing a Python
 * additional GUI. Elsewhere (in createScene, in a controller, without a GUI...), there may be no ImGui context or no
 * current window, and ImGui would crash: a Python exception is raised instead.
 */
struct ImGuiFrameGuard
{
    ImGuiFrameGuard()
    {
        if (!isDrawingPythonGUI())
        {
            throw std::runtime_error(
                "ImGui functions can only be called in the doDraw method of an additional GUI "
                "registered with SofaImGui.registerAdditionalGUI()");
        }
    }
};

} // namespace sofaimgui::python3

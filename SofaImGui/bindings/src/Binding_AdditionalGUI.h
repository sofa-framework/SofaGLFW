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

#include <pybind11/pybind11.h>
#include <SofaImGui/guis/BaseAdditionalGUI.h>

namespace sofaimgui::python3
{

/**
 * An additional GUI implemented in Python.
 *
 * It wraps a Python object which implements:
 *  - getWindowName() -> str: the title of the window (read once, at registration)
 *  - getWindowIcon() -> str: optional, an icon of the font (read once, at registration)
 *  - doDraw(root: Sofa.Core.Node): draws the content of the window with the functions of SofaImGui.imgui
 */
class PythonAdditionalGUI : public guis::BaseAdditionalGUI
{
public:
    PythonAdditionalGUI(pybind11::object gui, std::string windowName, std::string windowIcon);
    ~PythonAdditionalGUI() override;

    std::string getWindowName() const override;
    std::string getWindowIcon() const override;

    /// The wrapped Python object. The GIL must be held to use it.
    const pybind11::object& getPythonObject() const { return m_gui; }

private:
    void doDraw(sofa::core::sptr<sofa::simulation::Node> groot) override;

    pybind11::object m_gui;
    std::string m_windowName;
    std::string m_windowIcon;

    /// Last error raised by doDraw: an error is logged once, but displayed in the window as long as it occurs
    std::string m_lastError;
};

void moduleAddAdditionalGUI(pybind11::module_& m);

} // namespace sofaimgui::python3

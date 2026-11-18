#!/usr/bin/env python3
"""分解した組み立て図を preview/assembly.png に描く（見た目の確かめ用）"""
import os
import sys

import vtk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_camera_mount as M  # noqa: E402


def main():
    cam, fit = M.Cam(), M.Fit()
    d = M.derive(cam, fit)
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    parts = [("front_shell", M.front_shell, (0.29, 0.56, 0.85), (0, -14, 0)),
             ("back_shell", M.back_shell, (0.88, 0.54, 0.24), (0, 10, 0)),
             ("base", M.base, (0.35, 0.64, 0.41), (0, 0, -14))]
    for _, fn, col, off in parts:
        g, s = fn(cam, fit, d, 0.25)
        pd = M.to_polydata(g, s, 0.5)
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(pd)
        m.ScalarVisibilityOff()
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*col)
        a.SetPosition(*off)
        ren.AddActor(a)
    # 基板（緑）とインサート（灰）の目安
    for bounds, col in [((-16, 16, -2.0, -0.4, -16, 16), (0.15, 0.45, 0.2)),
                        ((-5.25, 5.25, d.insert_y - 5.25, d.insert_y + 5.25, -d.H - 14 - d.base_h - 22,
                          -d.H - 14 - d.base_h - 2), (0.6, 0.6, 0.6))]:
        src = vtk.vtkCubeSource()
        src.SetBounds(*bounds)
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(src.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*col)
        ren.AddActor(a)
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.AddRenderer(ren)
    rw.SetSize(800, 800)
    app = vtk.vtkImageAppend()
    app.SetAppendAxis(0)
    for pos in [(-110, -160, 50), (120, 150, 40)]:   # 左: 前から，右: 後ろから
        c = ren.GetActiveCamera()
        c.SetFocalPoint(0, 0, -15)
        c.SetPosition(*pos)
        c.SetViewUp(0, 0, 1)
        ren.ResetCamera()
        c.Zoom(1.15)
        rw.Render()
        w = vtk.vtkWindowToImageFilter()
        w.SetInput(rw)
        w.Update()
        im = vtk.vtkImageData()
        im.DeepCopy(w.GetOutput())
        app.AddInputData(im)
    app.Update()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "preview", "assembly.png")
    pw = vtk.vtkPNGWriter()
    pw.SetFileName(out)
    pw.SetInputData(app.GetOutput())
    pw.Write()
    print(out)


if __name__ == "__main__":
    main()

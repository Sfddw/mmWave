import types
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem
from pyqtgraph.Qt import QtCore, QtGui


class GLTextItem(GLGraphicsItem):
    def __init__(self, X=None, Y=None, Z=None, text=None):
        GLGraphicsItem.__init__(self)

        self.text = text
        self.X = X
        self.Y = Y
        self.Z = Z
        self.font = QtGui.QFont('Helvetica', 16)

    def setFont(self, fontObj):
        self.font = fontObj
        self.update()

    def setGLViewWidget(self, GLViewWidget):
        self.GLViewWidget = GLViewWidget

        if not hasattr(self.GLViewWidget, "_gl_text_color"):
            self.GLViewWidget._gl_text_color = QtGui.QColor(QtCore.Qt.white)

        if not hasattr(self.GLViewWidget, "qglColor"):
            def _compat_qglColor(view, color):
                view._gl_text_color = QtGui.QColor(color)
            self.GLViewWidget.qglColor = types.MethodType(_compat_qglColor, self.GLViewWidget)

        if not hasattr(self.GLViewWidget, "renderText"):
            def _compat_renderText(view, x, y, z, text):
                try:
                    # print("DEBUG text =", text)

                    proj = view.projectionMatrix()
                    vmat = view.viewMatrix()

                    vec = QtGui.QVector4D(float(x), float(y), float(z), 1.0)
                    view_vec = vmat.map(vec)
                    clip = proj.map(view_vec)

                    if clip.w() == 0:
                        return

                    ndc_x = clip.x() / clip.w()
                    ndc_y = clip.y() / clip.w()
                    ndc_z = clip.z() / clip.w()

                    if ndc_z < -1 or ndc_z > 1:
                        return

                    rect = view.rect()
                    screen_x = int((ndc_x + 1.0) * 0.5 * rect.width())
                    screen_y = int((1.0 - ndc_y) * 0.5 * rect.height())

                    # print("DEBUG screen xy =", screen_x, screen_y)

                    painter = QtGui.QPainter(view)
                    painter.setRenderHint(QtGui.QPainter.TextAntialiasing)
                    painter.setFont(view.font())
                    painter.setPen(getattr(view, "_gl_text_color", QtGui.QColor(QtCore.Qt.white)))
                    painter.drawText(screen_x, screen_y - 10, str(text))
                    painter.end()

                except Exception as e:
                    import traceback
                    print("compat renderText error:", e)
                    traceback.print_exc()

            self.GLViewWidget.renderText = types.MethodType(_compat_renderText, self.GLViewWidget)

    def setText(self, text):
        self.text = text
        self.update()

    def setX(self, X):
        self.X = float(X) if X is not None else None
        self.update()

    def setY(self, Y):
        self.Y = float(Y) if Y is not None else None
        self.update()

    def setZ(self, Z):
        self.Z = float(Z) if Z is not None else None
        self.update()

    def setPosition(self, X, Y, Z):
        self.X = float(X) + 0.25
        self.Z = float(Z) + 0.6
        self.Y = float(Y)
        self.text = '(' + str(X)[:4] + ', ' + str(Y)[:4] + ', ' + str(Z)[:4] + ')'
        self.update()

    def paint(self):
        try:
            if self.X is None or self.Y is None or self.Z is None or self.text is None:
                return

            self.GLViewWidget.setFont(self.font)
            self.GLViewWidget.qglColor(QtCore.Qt.white)
            self.GLViewWidget.renderText(
                float(self.X),
                float(self.Y),
                float(self.Z),
                str(self.text)
            )

        except Exception as e:
            import traceback
            print("GLTextItem paint error:", e)
            traceback.print_exc()
pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

Rectangle {
    id: plot
    color: "#101014"
    readonly property int tickIntervals: 8
    function rangeLabel(index) {
        const sample = backend.delayMin + index*(backend.delayMax-backend.delayMin-1)/plot.tickIntervals;
        return isFinite(backend.radarZeroSample) ? ((sample-backend.radarDisplayZeroSample)*backend.radarMetersPerSample).toFixed(2) + " m" : sample.toFixed(0) + " samp";
    }
    Label { id: rangeMeasure; visible: false; text: plot.rangeLabel(plot.tickIntervals) }
    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 20
        Label {
            Layout.alignment: Qt.AlignHCenter
            text: "Range–Doppler · " + (backend.radarLinearScale ? "linear power" : "dBFS") + " · " + backend.radarMinDb + " to " + backend.radarMaxDb + " dBFS"
            font.pixelSize: 20
        }
        Item {
            id: chart
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.leftMargin: Math.max(90, rangeMeasure.implicitWidth + 12)
            Layout.bottomMargin: 50
            RetainedTexture {
                id: samples
                objectName: "dopplerTexture"
                width: Math.max(1, backend.angleSize)
                height: Math.max(1, backend.delaySize)
                source: "image://dopplermap/" + backend.dopplerFrame
            }
            ShaderEffect {
                objectName: "dopplerRectShader"
                onStatusChanged: if (status === ShaderEffect.Error) console.warn("Doppler shader:", log)
                anchors.fill: parent
                property var source: ShaderEffectSource { sourceItem: samples; hideSource: true; smooth: true }
                property real axisSpan: backend.dopplerDataMaximum-backend.dopplerDataMinimum
                property real xLow: (backend.velocityMinimum-backend.dopplerDataMinimum)/axisSpan
                property real xHigh: (backend.velocityMaximum-backend.dopplerDataMinimum)/axisSpan
                vertexShader: "doppler_rect.vert.qsb"
                fragmentShader: "doppler_rect.frag.qsb"
            }
            Repeater {
                model: plot.tickIntervals + 1
                Item {
                    required property int index
                    x: index * chart.width/plot.tickIntervals
                    height: chart.height
                    Rectangle { width: 1; height: parent.height; color: "#30ffffff" }
                    Label {
                        anchors.top: parent.bottom
                        anchors.horizontalCenter: parent.left
                        text: {
                            const span = backend.velocityMaximum-backend.velocityMinimum;
                            const v = backend.velocityMinimum + index*span/plot.tickIntervals;
                            const digits = Math.min(9, Math.max(0, Math.ceil(-Math.log10(span/plot.tickIntervals))+1));
                            return span < 1e-6 ? v.toExponential(4) : v.toFixed(digits);
                        }
                    }
                }
            }
            Repeater {
                model: plot.tickIntervals + 1
                Item {
                    required property int index
                    y: (1-index/plot.tickIntervals)*chart.height
                    width: chart.width
                    Rectangle { width: parent.width; height: 1; color: "#30ffffff" }
                    Label {
                        anchors.right: parent.left
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.top
                        text: plot.rangeLabel(index)
                    }
                }
            }
            Item {
                objectName: "dopplerZeroRangeLine"
                readonly property real fraction: (backend.radarDisplayZeroSample-backend.delayMin) / Math.max(1,backend.delayMax-backend.delayMin-1)
                visible: isFinite(backend.radarZeroSample) && fraction >= 0 && fraction <= 1
                y: (1-fraction)*chart.height
                width: chart.width
                Rectangle { width: parent.width; height: 2; color: "#a0ffffff" }
                Label {
                    anchors.right: parent.right
                    anchors.bottom: parent.top
                    text: "0 m"
                    color: "white"
                }
            }
        }
        Label { Layout.alignment: Qt.AlignHCenter; text: "Equivalent radial velocity (m/s, positive receding)" }
        Label {
            Layout.fillWidth: true
            horizontalAlignment: Text.AlignHCenter
            wrapMode: Text.Wrap
            color: "#d8a657"
            text: backend.dopplerProcessingInfo
        }
        Label { Layout.fillWidth: true; text: backend.radarStatus; wrapMode: Text.Wrap; horizontalAlignment: Text.AlignHCenter }
    }
}

pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import QtCharts
import "../common" as Common
import "../common" as IQ

Common.ESPARGOSApplication {
	id: window
	visible: true
	minimumWidth: 1280
	minimumHeight: 800

	title: "Pulse Radar Analyzer"

	// Universal antenna colour coding (same palette/order as the web interface)
	property var colorCycle: ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f"]
	property var antidToColorIndex: [4, 5, 6, 7, 0, 1, 2, 3]
	function antennaColor(antid) { return colorCycle[antidToColorIndex[antid]] }
	function formatDbfs(value) { return isFinite(value) ? value.toFixed(1) + " dBFS" : "−∞ dBFS" }

	// Front view of the array: top row antids 4..7, bottom row 0..3
	property var frontViewRows: [[4, 5, 6, 7], [0, 1, 2, 3]]

	property int requestedPingFirstSample: 0
	property int requestedPingLastSample: -1
	readonly property int lastTraceSample: Math.max(1, backend.traceSampleCount - 1)
	readonly property int pingLastSample: requestedPingLastSample < 0
		? lastTraceSample : Math.min(requestedPingLastSample, lastTraceSample)
	readonly property int pingFirstSample: Math.min(requestedPingFirstSample, pingLastSample - 1)

    component SampleWindowSelector: ComboBox {
        required property string configKey
        property string configProp: "currentValue"
        property bool allowRawOrder: false
        textRole: "text"
        valueRole: "value"
        model: [{value: 0, text: "Auto (TX repeat)"}]
            .concat(allowRawOrder ? [{value: -1, text: "Off (raw order)"}] : [])
            .concat([256, 512, 1024, 2048, 4096, 8192].map(n => ({value: n, text: n + " samples"})))
        Component.onCompleted: appDrawer.configManager.register(this)
        onCurrentValueChanged: appDrawer.configManager.onControlChanged(this)
    }

    component RadarRangeField: TextField {
        id: rangeField
        required property bool upperBound
        property bool edited: false
        readonly property real sample: upperBound ? backend.delayMax : backend.delayMin
        readonly property real meters: (sample - backend.radarDisplayZeroSample) * backend.radarMetersPerSample
        enabled: isFinite(backend.radarZeroSample)
        placeholderText: "Calibrate range first"
        Layout.fillWidth: true
        selectByMouse: true
        validator: DoubleValidator { locale: "C"; notation: DoubleValidator.StandardNotation }
        function refresh() {
            text = isFinite(meters) ? meters.toFixed(3) : "";
        }
        onMetersChanged: if (!activeFocus) refresh()
        Component.onCompleted: refresh()
        onTextEdited: edited = true
        function commit() {
            if (edited) {
                if (upperBound && text.trim().length === 0)
                    backend.resetRadarRangeMaximum();
                else if (acceptableInput && text.trim().length > 0)
                    backend.setRadarRangeMeters(Number(text), upperBound);
                edited = false;
            }
            refresh();
        }
        onAccepted: commit()
        onActiveFocusChanged: if (!activeFocus) commit()
        ToolTip.visible: hovered
        ToolTip.text: upperBound
            ? "Enter meters or clear the field to follow the selected sample window."
            : "Enter meters. Snaps to the nearest received sample."
    }

    component RadarVelocityField: TextField {
        required property bool upperBound
        readonly property real value: upperBound ? backend.velocityMaximum : backend.velocityMinimum
        Layout.fillWidth: true
        selectByMouse: true
        validator: DoubleValidator { locale: "C"; decimals: 9; notation: DoubleValidator.ScientificNotation }
        function refresh() { text = value.toString(); }
        onValueChanged: if (!activeFocus) refresh()
        Component.onCompleted: refresh()
        onEditingFinished: {
            if (acceptableInput && text.trim().length > 0)
                backend.setRadarVelocity(Number(text), upperBound);
            refresh();
        }
    }

	/** RX drawer: the reusable IQ capture settings (replaces the CSI pool drawer) **/
	receiverDrawerComponent: Component {
		RadarRxDrawer {
            objectName: "radarRxDrawer"
			controller: iqcontrol
            enabled: !backend.txBusy
		}
	}

	/** App drawer: app-specific display settings only **/
	appDrawerComponent: Component {
		Common.AppDrawer {
			id: appDrawer
			title: "Radar settings"
            implicitWidth: 600
            objectName: "radarAppDrawer"
			endpoint: appconfig
			// Keep this addon's grid narrower than the drawer viewport. AppDrawer
			// then has no horizontal overflow to scroll, without changing the
			// shared component used by WiFi demos.
			contentLayout.width: Math.max(0, appDrawer.width - 40)

            TabBar {
                id: settingsTabs
                objectName: "radarSettingsTabs"
                Layout.columnSpan: 2
                Layout.fillWidth: true
                TabButton { text: "Display" }
                TabButton { text: "Transmitter" }
            }
            GridLayout {
                columns: 2
                Layout.columnSpan: 2
                Layout.fillWidth: true
                visible: settingsTabs.currentIndex === 0

			Label { text: "Mode"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
			ComboBox {
                objectName: "displayModeSelector"
				property string configKey: "display_mode"
				property string configProp: "currentValue"
				Component.onCompleted: appDrawer.configManager.register(this)
				onCurrentValueChanged: appDrawer.configManager.onControlChanged(this)
				implicitWidth: 180
				textRole: "text"
				valueRole: "value"
				model: [
					{ value: "power", text: "Power waterfall" },
					{ value: "phase", text: "Relative phase" },
					{ value: "time", text: "Time domain I/Q" },
					{ value: "ping", text: "Ping TX / Time IQ" },
					{ value: "constellation", text: "I/Q constellation" },
					{ value: "angle", text: "Ping angle of arrival" },
					{ value: "radar", text: "2D Range-Azimuth Radar Map" },
                    { value: "doppler", text: "Range-Doppler (rectangular)" }
				]
				currentValue: "power"
			}

			Label { visible: !backend.radarMode && !backend.angleMode; text: "FFT"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
			ComboBox {
				visible: !backend.radarMode && !backend.angleMode
                property string configKey: "fft_size"
				property string configProp: "currentValue"
				Component.onCompleted: appDrawer.configManager.register(this)
				onCurrentValueChanged: appDrawer.configManager.onControlChanged(this)
				implicitWidth: 180
				model: [256, 512, 1024]
				currentIndex: 2
				ToolTip.visible: hovered
				ToolTip.text: "Trace length in RX samples. Use equal TX and RX sample rates for one 256-sample pulse per chunk."
			}

			Label { visible: !backend.radarMode && !backend.angleMode; text: "Use Calibration"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
			Switch {
				visible: !backend.radarMode && !backend.angleMode
                property string configKey: "apply_calibration"
				property string configProp: "checked"
				Component.onCompleted: appDrawer.configManager.register(this)
				onCheckedChanged: appDrawer.configManager.onControlChanged(this)
				checked: true
				ToolTip.visible: hovered
				ToolTip.text: "Apply the fine per-sensor time/phase calibration to the relative-phase display. No effect until a calibration has been run (drawer button or startup)."
			}

			Label { visible: !backend.radarMode && !backend.angleMode; text: "Complete only"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
			Switch {
				visible: !backend.radarMode && !backend.angleMode
                property string configKey: "complete_only"
				property string configProp: "checked"
				Component.onCompleted: appDrawer.configManager.register(this)
				onCheckedChanged: appDrawer.configManager.onControlChanged(this)
				checked: false
				ToolTip.visible: hovered
				ToolTip.text: "Show only rows with all scheduled samples from the selected antennas. With this off, missing antenna data appears grey."
			}


            Label { text: "Range-zero window"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
            SampleWindowSelector {
                objectName: "rangeZeroWindowSelector"
                configKey: "range_zero_window_samples"
                allowRawOrder: true
                ToolTip.visible: hovered
                ToolTip.text: "Set the window length in RX samples. Radar maps are capped at one TX repeat. Off keeps Ping and Time IQ in received sample order."
            }

			Label { text: "Clutter removal"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
			Switch {
				id: removeLosSwitch
                objectName: "clutterRemovalSwitch"
				property string configKey: "remove_los"
				property string configProp: "checked"
				Component.onCompleted: appDrawer.configManager.register(this)
				onCheckedChanged: appDrawer.configManager.onControlChanged(this)
				checked: false
				ToolTip.visible: hovered
				ToolTip.text: "Subtract static background in Ping/time, angle of arrival, and both radar maps. Manual: capture it with the button. Automatic: continuously learn recent acquisitions to emphasize moving targets."
			}

            Label { text: "Clutter mode"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
            ComboBox {
                id: clutterModeSelector
                objectName: "clutterModeSelector"
                property string configKey: "clutter_mode"
                property string configProp: "currentValue"
                Component.onCompleted: appDrawer.configManager.register(this)
                onCurrentValueChanged: appDrawer.configManager.onControlChanged(this)
                implicitWidth: 180
                textRole: "text"
                valueRole: "value"
                model: [
                    {value: "manual", text: "Manual (200 chunks)"},
                    {value: "automatic", text: "Automatic (rolling)"},
                    {value: "zero_doppler", text: "Zero Doppler (CPI mean)"}
                ]
                currentValue: "manual"
                ToolTip.visible: hovered
                ToolTip.text: "Automatic subtracts the previous 16 raw-IQ chunks, retaining at most 0.4 seconds of history. Stationary targets fade and slow motion may be attenuated. Zero Doppler subtracts the coherent mean over each processed Radar observation in Angle and range–angle, over the selected observation in range–Doppler, or over up to 64 received chunks in the snapshot views."
            }

            Label { text: "Clutter map size"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
            SampleWindowSelector {
                objectName: "clutterMapSizeSelector"
                configKey: "clutter_samples"
                enabled: backend.clutterMode !== "zero_doppler"
                ToolTip.visible: hovered
                ToolTip.text: "Set how many RX samples Manual and Automatic clutter learn from the start of the TX repeat. Samples outside the map are left untouched."
            }

			// Empty label slot to align the action button onto the right side column layout
			Item {
				Layout.fillWidth: true
				height: 1
			}
			Button {
				text: "Calibrate Clutter"
                objectName: "calibrateClutterButton"
                enabled: backend.clutterMode === "manual"
				Layout.preferredWidth: 180
				onClicked: backend.calibrateClutter()
				ToolTip.visible: hovered
				ToolTip.text: "With the scene clear of moving targets, collect at least 200 applicable synchronized RX chunks and cover every sample of the selected map. Recalibrate after changing the map size."
			}

			Label {
				Layout.columnSpan: 2
				Layout.fillWidth: true
				text: backend.clutterStatusText
				color: (backend.clutterStatusText === "Clutter removal active" || (backend.clutterMode === "automatic" && removeLosSwitch.checked)) ? "#9fd18b" : (backend.clutterStatusText === "Calibrating clutter..." ? "#f2c14e" : "#9aa4b2")
				font.pixelSize: 12
				font.bold: true
				font.family: "monospace"
				horizontalAlignment: Text.AlignLeft
				Layout.topMargin: 4
				Layout.bottomMargin: 8
			}



            Label { visible: backend.radarMode; text: "Range start [m]"; Layout.alignment: Qt.AlignRight }
            RadarRangeField { visible: backend.radarMode; objectName: "radarMinRangeField"; upperBound: false }
            Label { visible: backend.radarMode; text: "Range end [m]"; Layout.alignment: Qt.AlignRight }
            RadarRangeField { visible: backend.radarMode; objectName: "radarMaxRangeField"; upperBound: true }
            Label {
                Layout.columnSpan: 2
                Layout.fillWidth: true
                visible: backend.radarMode
                text: isFinite(backend.radarZeroSample)
                    ? "Range grid: " + backend.radarMetersPerSample.toFixed(3) + " m/sample · applied samples " + backend.delayMin + "–" + backend.delayMax
                    : "Use Sync + Calibration to enter observation limits in meters."
                color: "#9aa4b2"
                font.pixelSize: 11
                wrapMode: Text.Wrap
            }

            Label { visible: backend.dopplerMode; text: "Observation time"; Layout.alignment: Qt.AlignRight }
            ComboBox {
                objectName: "dopplerObservationSelector"
                visible: backend.dopplerMode
                property string configKey: "doppler_observation_ms"
                property string configProp: "currentValue"
                textRole: "text"; valueRole: "value"
                model: [
                    {value: 5, text: "5 ms"},
                    {value: 10, text: "10 ms"},
                    {value: 20, text: "20 ms"},
                    {value: 25, text: "25 ms"},
                    {value: 50, text: "50 ms"},
                    {value: 100, text: "100 ms"},
                    {value: 150, text: "150 ms"},
                    {value: 250, text: "250 ms"},
                    {value: 500, text: "500 ms"},
                    {value: 1000, text: "1 s"},
                    {value: 2000, text: "2 s"},
                    {value: 5000, text: "5 s"}
                ]
                Component.onCompleted: appDrawer.configManager.register(this)
                onCurrentValueChanged: appDrawer.configManager.onControlChanged(this)
                ToolTip.visible: hovered
                ToolTip.text: "Maximum age of samples combined coherently. A window shorter than the burst interval may contain only one burst and give poor velocity resolution. Longer observations separate closer velocities but smear changing targets. The velocity grid is chosen automatically from the acquired aperture and the limits below."
            }
            Label { visible: backend.dopplerMode; text: "Velocity start [m/s]"; Layout.alignment: Qt.AlignRight }
            RadarVelocityField {
                objectName: "dopplerMinVelocityField"
                upperBound: false
                visible: backend.dopplerMode
            }
            Label { visible: backend.dopplerMode; text: "Velocity end [m/s]"; Layout.alignment: Qt.AlignRight }
            RadarVelocityField {
                objectName: "dopplerMaxVelocityField"
                upperBound: true
                visible: backend.dopplerMode
            }
            Label {
                Layout.columnSpan: 2
                Layout.fillWidth: true
                visible: backend.radarMode
                text: "Range controls apply to both maps. Velocity limits accept 9 decimal places; widening the plot does not resolve aliases."
                wrapMode: Text.Wrap
                font.pixelSize: 11
                color: "#9aa4b2"
            }

            Label { visible: backend.radarMode; text: "Radar color scale"; Layout.alignment: Qt.AlignRight }
            ComboBox {
                objectName: "radarScaleSelector"
                visible: backend.radarMode
                property string configKey: "radar_scale"
                property string configProp: "currentIndex"
                function encode(index) { return index === 1 ? "linear" : "db"; }
                function decode(value) { return value === "linear" ? 1 : 0; }
                model: ["dB", "Linear power"]
                Component.onCompleted: appDrawer.configManager.register(this)
                onCurrentIndexChanged: appDrawer.configManager.onControlChanged(this)
            }

            Label { visible: backend.radarMode && !backend.dopplerMode; text: "Relative per ring"; Layout.alignment: Qt.AlignRight }
            Switch {
                objectName: "radarRelativeScaleSwitch"
                visible: backend.radarMode && !backend.dopplerMode
                property string configKey: "radar_relative"
                property string configProp: "checked"
                Component.onCompleted: appDrawer.configManager.register(this)
                onCheckedChanged: appDrawer.configManager.onControlChanged(this)
            }

            Label { visible: backend.radarMode; text: "Color limits [dBFS]"; Layout.alignment: Qt.AlignRight }
            ColumnLayout {
                visible: backend.radarMode
                Layout.fillWidth: true
                spacing: 0
                RangeSlider {
                    id: radarPowerLimits
                    objectName: "radarPowerRangeSlider"
                    property alias minimumValue: radarPowerLimits.first.value
                    property alias maximumValue: radarPowerLimits.second.value
                    Layout.fillWidth: true
                    from: -120
                    to: 20
                    stepSize: 1
                    snapMode: RangeSlider.SnapAlways
                    first.value: -50
                    second.value: 0
                    first.onValueChanged: {
                        if (first.value >= second.value) first.value = second.value - 1;
                    }
                    second.onValueChanged: {
                        if (second.value <= first.value) second.value = first.value + 1;
                    }
                }
                Label {
                    text: "Min " + radarPowerLimits.first.value.toFixed(0) + "   ·   Max " + radarPowerLimits.second.value.toFixed(0)
                    font.pixelSize: 11
                    Layout.alignment: Qt.AlignHCenter
                }
                QtObject {
                    property string configKey: "radar_min_db"
                    property string configProp: "value"
                    property alias value: radarPowerLimits.minimumValue
                    Component.onCompleted: appDrawer.configManager.register(this)
                    onValueChanged: appDrawer.configManager.onControlChanged(this)
                }
                QtObject {
                    property string configKey: "radar_max_db"
                    property string configProp: "value"
                    property alias value: radarPowerLimits.maximumValue
                    Component.onCompleted: appDrawer.configManager.register(this)
                    onValueChanged: appDrawer.configManager.onControlChanged(this)
                }
            }

            }
            RadarTxSettings {
                visible: settingsTabs.currentIndex === 1
                Layout.columnSpan: 2
                Layout.fillWidth: true
            }



		}
	}

	/** Individual board views; spatial and Doppler modes use all RX antennas. **/
	ColumnLayout {
		anchors.fill: parent
		anchors.margins: 10
		spacing: 8

		TabBar {
			id: boardTabs
            objectName: "receiveBoardTabs"
            currentIndex: backend.activeBoard
			visible: backend.boardCount > 1 && !backend.angleMode && !backend.radarMode
			Layout.fillWidth: true
			z: 20
			onCurrentIndexChanged: backend.set_active_board(currentIndex)
			Repeater {
				model: backend.boardCount
				TabButton {
					required property int index
					text: backend.boardRoleLabels[index] || ("Board " + (index + 1) + " · " + backend.boardHosts[index])
				}
			}
		}
		RowLayout {
			objectName: "pingTraceControls"
			visible: backend.pingMode
			spacing: 8

			Label { text: "First sample" }
			SpinBox {
				objectName: "pingFirstSample"
				Accessible.name: "First sample"
				Layout.preferredWidth: 160
				from: 0
				to: window.pingLastSample - 1
				value: window.pingFirstSample
				editable: true
				onValueModified: window.requestedPingFirstSample = value
			}
			Label { text: "Last sample" }
			SpinBox {
				objectName: "pingLastSample"
				Accessible.name: "Last sample"
				Layout.preferredWidth: 160
				from: window.pingFirstSample + 1
				to: window.lastTraceSample
				value: window.pingLastSample
				editable: true
				onValueModified: window.requestedPingLastSample = value
			}
			Button {
				objectName: "pingFullRange"
				text: "Full range"
				enabled: window.requestedPingFirstSample !== 0 || window.requestedPingLastSample >= 0
				onClicked: {
					window.requestedPingFirstSample = 0
					window.requestedPingLastSample = -1
				}
			}
			CheckBox { id: showPingI; objectName: "showPingI"; text: "I"; checked: true }
			CheckBox { id: showPingQ; objectName: "showPingQ"; text: "Q"; checked: true }
			CheckBox { id: showPingFilter; objectName: "showPingFilter"; text: "Matched filter"; checked: true }
		}
		StackLayout {
			Layout.fillWidth: true
			Layout.fillHeight: true
			currentIndex: backend.dopplerMode ? 3 : (backend.radarMode ? 2 : (backend.angleMode ? 1 : 0))


			// SCREEN 1: Multi-Antenna Waterfall/Chart Grid View
			ColumnLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
				spacing: 8
				visible: !backend.angleMode && !backend.radarMode

		Repeater {
			model: window.frontViewRows.length
			RowLayout {
				required property int index
				property var rowAntids: window.frontViewRows[index]
				Layout.fillWidth: true
				Layout.fillHeight: true
				spacing: 8

				Repeater {
					model: rowAntids.length
					Rectangle {
						id: antennaPanel
						required property int index
						property int antid: rowAntids[index]
						Layout.fillWidth: true
						Layout.fillHeight: true
						color: "#101014"
						border.color: window.antennaColor(antid)
						border.width: 2
						radius: 4

						ColumnLayout {
							anchors.fill: parent
							anchors.margins: 6
							spacing: 4

							Label {
								text: backend.rxSensorLabels[antennaPanel.antid] || ""
								color: window.antennaColor(antennaPanel.antid)
								font.bold: true
								font.pixelSize: 13
							}

							Item {
								Layout.fillWidth: true
								Layout.fillHeight: true

								Image {
									id: displayImage
									anchors.fill: parent
									visible: !backend.timeDomain && !backend.constellation && !backend.angleMode
									fillMode: Image.Stretch
									cache: false
									smooth: false
									source: "image://display" + antennaPanel.antid

									Timer {
										interval: 1000 / 25
										running: displayImage.visible
										repeat: true
										onTriggered: displayImage.source =
											"image://display" + antennaPanel.antid + "?" + Date.now()
									}
								}

								Loader {
									anchors.fill: parent
									active: backend.timeDomain
									sourceComponent: Component {
										ChartView {
											id: timeChart
											property int antid: antennaPanel.antid
											property real correlationLimit: 1
											legend.visible: false
											antialiasing: true
											backgroundColor: "#101014"
											backgroundRoundness: 0
											dropShadowEnabled: false
											margins { top: 0; bottom: 0; left: 0; right: 0 }

											ValueAxis {
												id: sampleAxis
												min: backend.pingMode ? window.pingFirstSample : 0
												max: backend.pingMode ? window.pingLastSample : window.lastTraceSample
												labelsVisible: false
												gridVisible: false
												lineVisible: false
											}

											ValueAxis {
												id: adcAxis
												min: -backend.adcFullScale
												max: backend.adcFullScale
												tickCount: 5
												labelsVisible: false
												lineVisible: false
												gridLineColor: "#37373b"
											}

											ValueAxis {
												id: correlationAxis
												min: -timeChart.correlationLimit
												max: timeChart.correlationLimit
												labelsVisible: false
												lineVisible: false
												gridVisible: false
											}

											LineSeries {
												id: iTrace
												axisX: sampleAxis
												axisY: adcAxis
												color: "#2c7fb8"
												width: 1.25
												visible: !backend.pingMode || showPingI.checked
												useOpenGL: Qt.platform.os === "linux"
											}

											LineSeries {
												id: qTrace
												axisX: sampleAxis
												axisY: adcAxis
												color: "#d95f0e"
												width: 1.25
												visible: !backend.pingMode || showPingQ.checked
												useOpenGL: Qt.platform.os === "linux"
											}

											LineSeries {
												id: correlationTrace
												axisX: sampleAxis
												axisY: correlationAxis
												color: "#f2c14e"
												width: 1.5
												visible: backend.pingMode && showPingFilter.checked
											}

											ScatterSeries {
												id: correlationPeaks
												axisX: sampleAxis
												axisY: correlationAxis
												color: "#ffffff"
												borderColor: "#f2c14e"
												markerSize: 8
												visible: backend.pingMode && showPingFilter.checked
											}

											Timer {
												interval: 1000 / 25
												running: timeChart.visible
												repeat: true
												onTriggered: {
													const stats = backend.updateTimeChart(timeChart.antid, iTrace, qTrace, correlationTrace, correlationPeaks)
													if (stats.rmsDbfs !== undefined) {
														timeStats.rmsDbfs = stats.rmsDbfs
														timeStats.peakDbfs = stats.peakDbfs
														timeStats.pingIndices = stats.pingIndices || "-"
													}
													if (stats.correlationLimit !== undefined)
														timeChart.correlationLimit = stats.correlationLimit
												}
											}
										}
									}
								}

								Loader {
									anchors.centerIn: parent
									width: Math.min(parent.width, parent.height)
									height: width
									active: backend.constellation
									sourceComponent: Component {
										ChartView {
											id: constellationChart
											property int antid: antennaPanel.antid
											legend.visible: false
											antialiasing: true
											backgroundColor: "#101014"
											backgroundRoundness: 0
											dropShadowEnabled: false
											margins { top: 0; bottom: 0; left: 0; right: 0 }

											ValueAxis {
												id: constellationIAxis
												min: -backend.adcFullScale
												max: backend.adcFullScale
												tickCount: 5
												labelsVisible: false
												lineVisible: false
												gridLineColor: "#37373b"
											}

											ValueAxis {
												id: constellationQAxis
												min: -backend.adcFullScale
												max: backend.adcFullScale
												tickCount: 5
												labelsVisible: false
												lineVisible: false
												gridLineColor: "#37373b"
											}

											ScatterSeries {
												id: constellationPoints
												axisX: constellationIAxis
												axisY: constellationQAxis
												color: window.antennaColor(constellationChart.antid)
												borderColor: "transparent"
												markerSize: 3
												useOpenGL: Qt.platform.os === "linux"
											}

											Timer {
												interval: 1000 / 25
												running: constellationChart.visible
												repeat: true
												onTriggered: backend.updateConstellationChart(constellationChart.antid, constellationPoints)
											}

											Label {
												anchors.top: parent.top
												anchors.left: parent.left
												anchors.margins: 4
												text: "Q"
												color: "#9aa4b2"
												font.pixelSize: 10
												z: 2
											}

											Label {
												anchors.right: parent.right
												anchors.bottom: parent.bottom
												anchors.margins: 4
												text: "I"
												color: "#9aa4b2"
												font.pixelSize: 10
												z: 2
											}
										}
									}
								}

								Label {
									id: timeStats
									property real rmsDbfs: NaN
									property real peakDbfs: NaN
									property string pingIndices: "-"
									anchors.top: parent.top
									anchors.right: parent.right
									anchors.margins: 6
									visible: backend.timeDomain
									z: 2
									text: "RMS   " + window.formatDbfs(rmsDbfs) + "\nPeak  " + window.formatDbfs(peakDbfs)
										+ (backend.pingMode && showPingFilter.checked ? "\nPeak indices  " + pingIndices : "")
									color: "#d8dee9"
									font.family: "monospace"
									font.pixelSize: 11
									padding: 5
									background: Rectangle {
										color: "#c0101014"
										border.color: "#50545a"
										border.width: 1
										radius: 3
									}
								}
							}
						}
					}
				}
			}
		}
		PlotStatus {
			visible: backend.accumulatedCapture
			text: backend.captureStatus
			color: "#9aa4b2"
		}
	}
		
	Loader {
        Layout.fillWidth: true
        Layout.fillHeight: true
		active: backend.angleMode
		sourceComponent: Component {
			Rectangle {
				color: "#101014"
				border.color: "#3c4654"
				border.width: 1

				ColumnLayout {
					anchors.centerIn: parent
					anchors.fill: parent
					anchors.margins: 28
					spacing: 18

					Label {
						Layout.alignment: Qt.AlignHCenter
						text: isFinite(backend.angleEstimate) ? backend.angleEstimate.toFixed(1) + (backend.txActive ? " deg horizontal" : " deg azimuth") : "--"
						color: "#f2c14e"
						font.pixelSize: 72
						font.bold: true
					}

					Label {
						Layout.alignment: Qt.AlignHCenter
						visible: !backend.txActive
						text: isFinite(backend.elevationEstimate) ? backend.elevationEstimate.toFixed(1) + " deg elevation" : "-- elevation"
						color: "#8ecae6"
						font.pixelSize: 24
					}

					RowLayout {
						Layout.alignment: Qt.AlignHCenter
						enabled: backend.txActive && isFinite(backend.radarZeroSample)

						Label { text: "First range bin" }
						SpinBox {
							objectName: "angleFirstRangeBin"
							Accessible.name: "First range bin"
							to: backend.angleRangeMaximum
							value: backend.angleRangeFirst
							editable: true
							onValueModified: backend.setAngleRangeBound(value, false)
						}
						Label { text: "Last range bin" }
						SpinBox {
							objectName: "angleLastRangeBin"
							Accessible.name: "Last range bin"
							to: backend.angleRangeMaximum
							value: backend.angleRangeLast
							editable: true
							onValueModified: backend.setAngleRangeBound(value, true)
						}
						Button {
							objectName: "angleFullRange"
							text: "Full range"
							enabled: backend.angleRangeSelected
							onClicked: backend.resetAngleRange()
						}
					}

					ChartView {
						id: angleChart
                        objectName: "radarAngleChart"
                        property alias horizontalAxis: angleAxis
						Layout.fillWidth: true
						Layout.fillHeight: true
						Layout.minimumHeight: 260
						legend.visible: false
						antialiasing: true
						backgroundColor: "#101014"
						backgroundRoundness: 0
						margins { top: 8; bottom: 8; left: 8; right: 8 }

						ValueAxis {
							id: angleAxis
                            objectName: "radarAngleAxis"
                            reverse: false
							min: -90
							max: 90
							tickCount: 7
							labelFormat: "%.0f deg"
							titleText: backend.txActive ? "Horizontal angle" : "Azimuth"
							labelsColor: "#9aa4b2"
							gridLineColor: "#37373b"
						}

						ValueAxis {
							id: anglePowerAxis
							objectName: "radarAnglePowerAxis"
							min: backend.txActive ? backend.anglePowerTop - 50 : 0
							max: backend.txActive ? backend.anglePowerTop : 1
							titleText: backend.txActive ? "Power (dBFS)" : "Relative power"
							tickCount: 5
							labelsColor: "#9aa4b2"
							gridLineColor: "#37373b"
						}

						LineSeries {
							id: angleSpectrum
							axisX: angleAxis
							axisY: anglePowerAxis
							color: "#f2c14e"
							width: 2
						}

						Component.onCompleted: backend.updateAngleChart(angleSpectrum)
						Connections {
							target: backend
							function onAngleChanged() { backend.updateAngleChart(angleSpectrum); }
						}
					}

					PlotStatus {
						text: backend.angleStatus
						color: isFinite(backend.angleEstimate) ? "#9fd18b" : "#d8a657"
					}

				}
			}
		}
	}

	/** Adapt the waterfall image width to the window; debounce resize events.
	 *  Qt Charts modes render directly at their item's resolution. **/
	onWidthChanged: displayWidthDebounce.restart()
	Component.onCompleted: displayWidthDebounce.restart()
	Timer {
		id: displayWidthDebounce
		interval: 300
		repeat: false
		onTriggered: backend.set_display_width(Math.round((window.width - 60) / 4))
	}

		Loader {
		id: radarModeLoader
        Layout.fillWidth: true
        Layout.fillHeight: true
		active: backend.radarMode && !backend.dopplerMode

		sourceComponent: Component {
			Rectangle {
				id: radarRoot
				color: "#101014"
				anchors.fill: parent

				ColumnLayout {
					anchors.fill: parent
					anchors.margins: 20
					spacing: 12

					Label {
						Layout.alignment: Qt.AlignHCenter
						text: "Range–horizontal angle"
						color: "#ffffff"
						font.pixelSize: 20
						font.bold: true
					}

					// Combined Radar Visual Assembly Container
					Item {
						id: radarPlotContainer
						Layout.fillWidth: true
						Layout.fillHeight: true

						// Keep the source texture at the backend data resolution.
						// ShaderEffectSource hides it from the window without fading it.
                        RetainedTexture {
                            id: plotCanvas
                            objectName: "radarTexture"
                            width: Math.max(1, backend.angleSize)
                            height: Math.max(1, backend.delaySize)
                            // Loading a replacement must not blank the live shader.
                            source: "image://radarmap/" + backend.radarFrame
                        }

                        // Main Visual Panel (Fills container to properly share the bottom origin baseline)
						Rectangle {
							id: plotArea
							anchors.fill: parent
							color: "transparent" // Let background handle layout coloration

							property color lineColor: Qt.rgba(0.3, 0.3, 0.3, 0.9)
							property real lineWidth: 2.5

							ShaderEffect {
								id: shader
								// Match the grid radius and its bottom-center origin.
								width: 2 * gridOverlayCanvas.plotRadius
								height: gridOverlayCanvas.plotRadius
								anchors.horizontalCenter: parent.horizontalCenter
								anchors.bottom: parent.bottom
                                anchors.bottomMargin: 28
								onStatusChanged: if (status === ShaderEffect.Error) console.warn("Radar shader:", log)

								property variant source: ShaderEffectSource {
									sourceItem: plotCanvas
									hideSource: true
									smooth: true
									live: backend.radarMode
								}

								property int delay_min: backend.delayMin
								property int delay_max: backend.delayMax

								vertexShader: "vertex_shader.qsb"
								fragmentShader: "fragment_shader.qsb"
							}
						}

							Rectangle {
								id: scanMarker
								objectName: "radarScanDirection"
								readonly property var state: backend.txController.state
								readonly property var point: state.scan_point
								readonly property real bearing: Math.asin(-(point.u || 0))
								visible: backend.txActive && state.scan_enabled && point.azimuth !== undefined
								width: 3
								height: 14
								radius: 1.5
								color: "#70cf8e"
								opacity: 0.8
								z: 11
								x: gridOverlayCanvas.origin_x + Math.sin(bearing) * gridOverlayCanvas.plotRadius - width / 2
								y: gridOverlayCanvas.origin_y - Math.cos(bearing) * gridOverlayCanvas.plotRadius - height / 2
								rotation: bearing * 180 / Math.PI
								HoverHandler { id: scanMarkerHover }
								ToolTip.visible: scanMarkerHover.hovered
								ToolTip.text: "TX beam 1 · " + (point.azimuth || 0).toFixed(1) + "° azimuth · " + (point.elevation || 0).toFixed(1) + "° elevation"
							}

						// Polar Vector Ring Overlay Grid (Layered correctly on top)
						Canvas {
							id: gridOverlayCanvas
                            objectName: "radarGridOverlay"
							anchors.fill: parent
							z: 10

							property real plotRadius: Math.max(0, Math.min((width - 180) / 2, height - 68))
							property var origin_x: 0.5 * gridOverlayCanvas.width
							property var origin_y: gridOverlayCanvas.height - 28
							property var phi_num: 18
							property var text_color: "white"
							property var text_width: 1
							property var text_font: "14px sans-serif"

							property var delay_min: backend.delayMin
							property var delay_max: backend.delayMax

							onPaint: {
								var context = getContext("2d");
								if (!context) return;

								context.clearRect(0, 0, gridOverlayCanvas.width, gridOverlayCanvas.height);
								context.font = text_font;
								context.fillStyle = text_color;
								context.lineWidth = text_width;

								const radius = gridOverlayCanvas.plotRadius;
                                const totalSamples = delay_max - delay_min;
                                const metersPerSample = backend.radarMetersPerSample;
                                const zero = backend.radarDisplayZeroSample;
                                if (radius <= 0) return;
                                const rangeStart = (delay_min - zero) * metersPerSample;
                                const rangeEnd = (delay_max - zero) * metersPerSample;
                                const span = totalSamples * metersPerSample;
                                // Rounded meter intervals adapt to zoom and available label space.
                                const targetStep = span / Math.max(2, Math.floor(radius / 75));
                                const magnitude = Math.pow(10, Math.floor(Math.log10(targetStep)));
                                const normalized = targetStep / magnitude;
                                const majorStep = (normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 5 ? 5 : 10) * magnitude;
                                const decimals = Math.max(1, Math.ceil(-Math.log10(majorStep)));
                                function label(text, x, y, color, baseline) {
                                    context.save();
                                    context.font = "12px monospace";
                                    context.textAlign = "center";
                                    context.textBaseline = baseline || "middle";
                                    context.lineWidth = 3;
                                    context.strokeStyle = "#101014";
                                    context.strokeText(text, x, y);
                                    context.fillStyle = color;
                                    context.fillText(text, x, y);
                                    context.restore();
                                }
                                function ring(fraction, major) {
                                    context.beginPath();
                                    context.lineWidth = major ? 1.3 : 0.65;
                                    context.strokeStyle = major ? "rgba(225,235,245,0.60)" : "rgba(225,235,245,0.22)";
                                    context.arc(origin_x, origin_y, fraction * radius, Math.PI, 2 * Math.PI);
                                    context.stroke();
                                }
                                if (isFinite(zero)) {
                                    const minorStep = majorStep / 5;
                                    for (let tick = Math.ceil(rangeStart / minorStep); tick <= Math.floor(rangeEnd / minorStep); ++tick) {
                                        const distance = tick * minorStep;
                                        const fraction = (distance - rangeStart) / span;
                                        if (fraction <= 0 || fraction >= 1) continue;
                                        const major = tick % 5 === 0;
                                        ring(fraction, major);
                                        if (major) {
                                            const r = fraction * radius;
                                            const text = distance.toFixed(decimals) + " m";
                                            if (r > 65) label(text, origin_x + r * 0.707, origin_y - r * 0.707, "#bce7ff");
                                            if (r > 70 && radius - r > 70) {
                                                label(text, origin_x + r, origin_y + 8, "#bce7ff", "top");
                                                label(text, origin_x - r, origin_y + 8, "#bce7ff", "top");
                                            }
                                        }
                                    }
                                    label(rangeStart.toFixed(decimals) + " m", origin_x, origin_y + 8, "#bce7ff", "top");
                                    for (const side of [-1, 1])
                                        label(rangeEnd.toFixed(decimals) + " m", origin_x + side * radius, origin_y + 8, "#bce7ff", "top");
                                } else {
                                    for (let i = 1; i < 20; ++i) ring(i / 20, i % 5 === 0);
                                }
                                ring(1, true);

								// 2. Draw Angular/Azimuth Spoke Lines
								for (let i = -phi_num / 2; i <= phi_num / 2; i++) {
									const radians = (i / phi_num) * Math.PI;
									context.beginPath();
									const majorAngle = i % 3 === 0;
                                    context.strokeStyle = majorAngle ? "rgba(225,235,245,0.55)" : "rgba(225,235,245,0.22)";
                                    context.lineWidth = majorAngle ? 1.2 : 0.65;
									context.moveTo(origin_x, origin_y);
									context.lineTo(origin_x + Math.sin(radians) * radius, origin_y - Math.cos(radians) * radius);
									context.stroke();

									if (i % 3 !== 0) continue;
                                    let angleText = (180 / phi_num * i) + "°";
									context.fillStyle = text_color;

									if (i < 0) {
										context.textAlign = "right";
										context.textBaseline = "bottom";
									} else if (i == 0) {
										context.textAlign = "center";
										context.textBaseline = "bottom";
									} else {
										context.textAlign = "left";
										context.textBaseline = "bottom";
									}
									context.strokeStyle = "#101014";
                                    context.lineWidth = 3;
                                    context.strokeText(angleText, origin_x + Math.sin(radians) * (radius + 8), origin_y - Math.cos(radians) * (radius + 8));
                                    context.fillText(angleText, origin_x + Math.sin(radians) * (radius + 8), origin_y - Math.cos(radians) * (radius + 8));
								}
							}

							onWidthChanged: gridOverlayCanvas.requestPaint()
							onHeightChanged: gridOverlayCanvas.requestPaint()
						}

						ColumnLayout {
							id: radarColorbar
							anchors.right: parent.right
							anchors.rightMargin: 18
							anchors.verticalCenter: parent.verticalCenter
							width: 72
							height: Math.max(1, Math.min(parent.height - 24, gridOverlayCanvas.plotRadius * 1.15))
							spacing: 6
							z: 11

							Label {
								Layout.alignment: Qt.AlignHCenter
								text: (backend.radarRelativeScale ? "Directional power" : "Received power") + (backend.radarLinearScale ? "\n(full scale²)" : "\n(dBFS)")
								color: "#d7dde5"
								font.pixelSize: 10
								horizontalAlignment: Text.AlignHCenter
								wrapMode: Text.Wrap
							}

							Item {
								Layout.fillWidth: true
								Layout.fillHeight: true

								Rectangle {
									id: radarColorbarGradient
									width: 18
									anchors.top: parent.top
									anchors.bottom: parent.bottom
									anchors.horizontalCenter: parent.horizontalCenter
									border.color: "#aab4be"
									border.width: 1
									gradient: Gradient {
										GradientStop { position: 0.0; color: "#fde725" }
										GradientStop { position: 0.25; color: "#5ec962" }
										GradientStop { position: 0.5; color: "#21918c" }
										GradientStop { position: 0.75; color: "#3b528b" }
										GradientStop { position: 1.0; color: "#440154" }
									}
								}

								Label {
									anchors.top: parent.top
									anchors.left: radarColorbarGradient.right
									anchors.leftMargin: 5
									text: { backend.radarLinearScale; backend.radarMinDb; backend.radarMaxDb; return backend.radarColorbarLabel(1); }
									color: "#ffffff"
									font.pixelSize: 10
								}
								Label {
									anchors.bottom: parent.bottom
									anchors.left: radarColorbarGradient.right
									anchors.leftMargin: 5
									text: { backend.radarLinearScale; backend.radarMinDb; backend.radarMaxDb; return backend.radarColorbarLabel(0); }
									color: "#ffffff"
									font.pixelSize: 10
								}

								Repeater {
									model: 3
									Label {
										required property int index
										anchors.left: radarColorbarGradient.right
										anchors.leftMargin: 5
										y: parent.height * (index + 1) / 4 - height / 2
										text: { backend.radarLinearScale; backend.radarMinDb; backend.radarMaxDb; return backend.radarColorbarLabel(1 - (index + 1) / 4); }
										color: "#ffffff"
										font.pixelSize: 10
									}
								}
							}
						}

					}

					PlotStatus {
						objectName: "radarStatusLabel"
						text: backend.radarStatus
						color: backend.txActive ? "#9fd18b" : "#d8a657"
					}
				}

				Connections {
					target: backend
					ignoreUnknownSignals: true

					function onTxStateChanged() { gridOverlayCanvas.requestPaint(); }
                    function onRadarConfigChanged() {
						gridOverlayCanvas.requestPaint();
					}

				}
			}
		}
	}
        Loader {
            Layout.fillWidth: true
            Layout.fillHeight: true
            active: backend.dopplerMode
            sourceComponent: Component { DopplerPlot {} }
        }

	}
}

}

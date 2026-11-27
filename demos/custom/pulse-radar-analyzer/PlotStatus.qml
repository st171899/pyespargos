import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ScrollView {
    id: footer
    property alias text: label.text
    property alias color: label.color
    property int footerHeight: 56

    Layout.fillWidth: true
    Layout.minimumHeight: footerHeight
    Layout.preferredHeight: footerHeight
    Layout.maximumHeight: footerHeight
    clip: true
    contentWidth: availableWidth
    ScrollBar.horizontal.policy: ScrollBar.AlwaysOff

    Label {
        id: label
        width: footer.availableWidth
        textFormat: Text.PlainText
        horizontalAlignment: Text.AlignHCenter
        wrapMode: Text.Wrap
    }
}

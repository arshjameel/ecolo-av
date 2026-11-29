// page_shot.swift: a picture of one web page, drawn by WebKit off screen (macOS only).
//
//   swift tools/page_shot.swift URL OUT.png [WIDTH HEIGHT [WAIT_S [SCRIPT]]]
//
// It draws only the page, in a window that is never shown: never the desktop, never
// another program (the docs' rule: window-only pictures). WAIT_S (default 3) lets the
// page's own polling fill it in; SCRIPT (JavaScript) runs first, then one more second,
// such as `document.querySelector('[data-tab=drive]').click()`.

import AppKit
import WebKit

let args = CommandLine.arguments
guard args.count >= 3, let url = URL(string: args[1]) else {
    FileHandle.standardError.write("usage: swift tools/page_shot.swift URL OUT.png [W H [WAIT_S [SCRIPT]]]\n".data(using: .utf8)!)
    exit(2)
}
let out = URL(fileURLWithPath: args[2])
let width = args.count > 3 ? Double(args[3]) ?? 1280 : 1280
let height = args.count > 4 ? Double(args[4]) ?? 900 : 900
let wait = args.count > 5 ? Double(args[5]) ?? 3 : 3
let script = args.count > 6 ? args[6] : nil

let app = NSApplication.shared
app.setActivationPolicy(.prohibited)
let frame = NSRect(x: 0, y: 0, width: width, height: height)
let window = NSWindow(contentRect: frame, styleMask: [.borderless], backing: .buffered, defer: false)
let web = WKWebView(frame: frame, configuration: WKWebViewConfiguration())
window.contentView = web
web.load(URLRequest(url: url))

func shoot() {
    let config = WKSnapshotConfiguration()
    config.rect = frame
    web.takeSnapshot(with: config) { image, error in
        guard let image = image, let tiff = image.tiffRepresentation,
              let png = NSBitmapImageRep(data: tiff)?.representation(using: .png, properties: [:]) else {
            FileHandle.standardError.write("no picture: \(String(describing: error))\n".data(using: .utf8)!)
            exit(1)
        }
        do { try png.write(to: out) } catch { print("can't write \(out.path): \(error)"); exit(1) }
        print("\(out.path): \(Int(width))x\(Int(height))")
        exit(0)
    }
}

DispatchQueue.main.asyncAfter(deadline: .now() + wait) {
    if let script = script {
        web.evaluateJavaScript(script) { _, _ in
            DispatchQueue.main.asyncAfter(deadline: .now() + 1) { shoot() }
        }
    } else {
        shoot()
    }
}
app.run()

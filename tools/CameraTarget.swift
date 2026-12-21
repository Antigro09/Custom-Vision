// macOS calibration target. Use the display at its normal aspect ratio.
// Build with swiftc tools/CameraTarget.swift -o build/CameraTarget
// The optional status file is a single line of guidance from the capture tool.
import AppKit
import Foundation

final class TargetWindow: NSWindow {
    override var canBecomeKey: Bool { true }
    override func keyDown(with event: NSEvent) {
        switch event.charactersIgnoringModifiers {
        case "q", "\u{1b}": NSApp.terminate(nil)
        case "+", "=": target.fraction = min(0.79, target.fraction + 0.05)
        case "-": target.fraction = max(0.28, target.fraction - 0.05)
        default: return
        }
        target.needsDisplay = true
    }
}

final class TargetView: NSView {
    var fraction = 0.62
    var message = "Keep all 10 × 7 squares in view. Pause briefly at each angle."
    var tags: [NSImage] = []
    var photo: NSImage?
    var sceneFolder: String?
    var sceneName = ""
    var count = 1
    var tagScale: CGFloat = 1
    var offset: CGFloat = 0
    var rotation: CGFloat = 0
    override func draw(_ dirtyRect: NSRect) {
        let scale = window?.backingScaleFactor ?? 1
        let w = bounds.width, h = bounds.height
        let pitch = floor(min(w/12, h*fraction/7)*scale)/scale
        let x = floor((w-10*pitch)/2*scale)/scale
        let y = floor((h-7*pitch)/2*scale)/scale
        NSColor(white:0.94,alpha:1).setFill()
        bounds.fill()
        if sceneFolder != nil, let photo = photo, tags.count >= 3 {
            // A white quiet zone around each code, then one unannotated test
            // image. Scale uniformly so the scene keeps its original geometry.
            let panel = w * 0.18
            let ratio = min(0.58*w/photo.size.width, 0.49*h/photo.size.height)
            let pw = photo.size.width*ratio, ph = photo.size.height*ratio
            let px = round(w * 0.69 - pw/2), py = round(h * 0.55 - ph/2)
            NSGraphicsContext.current?.imageInterpolation = .high
            photo.draw(in:NSRect(x:px,y:py,width:pw,height:ph))
            NSGraphicsContext.current?.imageInterpolation = .none
            let side = floor(min(panel*0.77,0.135*h)*scale/8)*8/scale
            for i in 0..<3 {
                let center = CGFloat(i-1) * 0.174*h + h*0.55
                tags[i].draw(in:NSRect(x:round((panel-side)/2),y:round(center-side/2),width:side,height:side))
            }
            return
        }
        if !tags.isEmpty {
            let spacing = floor(min(0.23*h,0.15*w)*scale/8)*8/scale
            let width = max(8, (spacing*scale*tagScale/8).rounded()*8)/scale
            NSGraphicsContext.current?.imageInterpolation = .none
            let left = round(w * 0.36)
            let n = min(tags.count, count)
            for i in 0..<n {
                let col = CGFloat(i%3) - (n == 1 ? 0 : 1)
                let row = n > 3 ? (i < 3 ? 0.72 : -0.72) : 0.0
                let xc = left + col*spacing*1.33 + offset
                let yc = h/2 + row*spacing
                NSGraphicsContext.saveGraphicsState()
                let transform = NSAffineTransform()
                transform.translateX(by: round(xc), yBy: round(yc))
                transform.rotate(byDegrees: rotation)
                transform.concat()
                tags[i].draw(in:NSRect(x:-width/2,y:-width/2,width:width,height:width))
                NSGraphicsContext.restoreGraphicsState()
            }
            if let photo = photo {
                let ratio = min(w*0.27/photo.size.width,h*0.72/photo.size.height)
                let pw = photo.size.width*ratio, ph = photo.size.height*ratio
                NSGraphicsContext.current?.imageInterpolation = .high
                photo.draw(in:NSRect(x:round(w*0.80-pw/2),y:round((h-ph)/2),width:pw,height:ph))
            }
        } else {
            NSColor.black.setFill()
            for r in 0..<7 {
                for c in 0..<10 where (r+c)%2 == 0 {
                    NSRect(x:x+CGFloat(c)*pitch,y:y+CGFloat(r)*pitch,width:pitch,height:pitch).fill()
                }
            }
        }
        func center(_ text: String, _ ypos: CGFloat, _ size: CGFloat) {
            let style: [NSAttributedString.Key:Any] = [.font:NSFont.systemFont(ofSize:size,weight:.semibold), .foregroundColor:NSColor(white:0.15,alpha:1)]
            let line = text as NSString
            let length = line.size(withAttributes:style).width
            line.draw(at: NSPoint(x:(w-length)/2,y:ypos),withAttributes:style)
        }
        center(message,h-0.079*h,min(w/63,23))
        center(tags.isEmpty ? "1086    /    Camera calibration      •      + or − to resize      •      Esc to close" :
               "1086    /    AprilTag test      •      Measure the black outer edge      •      Esc to close",
               0.035*h, min(w/95,16))
    }
}
let app = NSApplication.shared
app.setActivationPolicy(.accessory)
let frame = NSScreen.main!.frame
let target = TargetView(frame:NSRect(origin:.zero,size:frame.size))
let window = TargetWindow(contentRect:frame,styleMask:[.borderless],backing:.buffered,defer:false)
window.level = .floating
window.isReleasedWhenClosed = false
window.collectionBehavior = [.moveToActiveSpace,.fullScreenAuxiliary]
window.contentView = target
if CommandLine.arguments.count > 2 {
    let folder = CommandLine.arguments[2]
    let firstID = CommandLine.arguments.count > 4 ? Int(CommandLine.arguments[4]) ?? 16 : 16
    guard firstID >= 0 && firstID <= 581 else { exit(2) }
    target.tags = (firstID...firstID+5).compactMap { NSImage(contentsOfFile:folder + "/tag" + String($0) + ".png") }
    guard target.tags.count == 6 else {
        fputs("Expected six consecutive tag PNGs. Generate them with scripts/benchmark_tags.py --export.\n", stderr)
        exit(2)
    }
    if CommandLine.arguments.count > 3 {
        let input = CommandLine.arguments[3]
        var isDir: ObjCBool = false
        if FileManager.default.fileExists(atPath:input,isDirectory:&isDir) && isDir.boolValue {
            target.sceneFolder = input
        } else { target.photo = NSImage(contentsOfFile:input) }
    }
    let screen = NSScreen.main!
    let mm = CGDisplayScreenSize(CGMainDisplayID()).width
    let width = floor(min(0.23*frame.height, 0.15*frame.width)*screen.backingScaleFactor/8)*8/screen.backingScaleFactor
    if target.sceneFolder == nil {
        print("Black edge, estimated mm", width * mm/frame.width, "points", width)
    } else {
        print("Cluster test. Send a PNG basename in the status file. Esc or CLOSE to exit.")
    }
    fflush(stdout)
    target.message = "Hold the camera still and keep the whole tag in view."
}
window.makeKeyAndOrderFront(nil)
app.activate(ignoringOtherApps:true)
if CommandLine.arguments.count > 1 {
    let file = CommandLine.arguments[1]
    Timer.scheduledTimer(withTimeInterval:0.2,repeats:true) { _ in
        guard let text = try? String(contentsOfFile:file, encoding:.utf8).trimmingCharacters(in:.whitespacesAndNewlines) else { return }
        if text == "CLOSE" { app.terminate(nil) }
        if let folder = target.sceneFolder {
            guard text != target.sceneName, text.range(of:"^[a-zA-Z0-9_-]+$", options:.regularExpression) != nil,
                  let image = NSImage(contentsOfFile:folder + "/" + text + ".png") else { return }
            target.sceneName = text
            target.photo = image
            target.needsDisplay = true
            print("scene", text)
            fflush(stdout)
            return
        }
        // A line like "6 0.25 -4" keeps the same six centers while changing
        // the apparent tag size and horizontal position. 0 clears all tags.
        let fields = text.split(separator: " ")
        if let first = fields.first, let n = Int(first), [0,1,3,6].contains(n), !target.tags.isEmpty {
            let size = fields.count > 1 ? Double(fields[1]) ?? 1 : 1
            let dx = fields.count > 2 ? Double(fields[2]) ?? 0 : 0
            target.tagScale = CGFloat(max(0.04, min(1, size)))
            target.offset = CGFloat(max(-24, min(24, dx)))
            let angle = fields.count > 3 ? Double(fields[3]) ?? 0 : 0
            target.rotation = CGFloat(max(-180, min(180, angle)))
            target.count = n
            target.message = "1086    /    AprilTag detection test     •     Please keep the camera still."
            target.needsDisplay = true
            return
        }
        if !text.isEmpty && text != target.message {
            target.message = text
            target.needsDisplay = true
        }
    }
}
app.run()

import AppKit
import SceneKit
import simd

// Run on macOS with a graphical login. The test uses an isolated view and no SSH.
@main struct ViewportCheck {
    static func main() throws {
        let root=URL(fileURLWithPath:FileManager.default.currentDirectoryPath)
        _ = NSApplication.shared
        let controller=Controller()
        let window=NSWindow(contentRect:NSRect(x:0,y:0,width:740,height:500),styleMask:[.borderless],backing:.buffered, defer:false)
        let view=ArmView(frame:window.contentRect(forFrameRect:window.frame))
        window.contentView=view
        try view.prepare(root);view.show(controller)
        precondition(view.links.count==8 && !controller.running)
        _ = view.snapshot()
        func event(_ kind:NSEvent.EventType,_ location:CGPoint)->NSEvent {
            NSEvent.mouseEvent(with:kind,location:location,modifierFlags:[],timestamp:0,
                               windowNumber:window.windowNumber,context:nil,eventNumber:0,clickCount:1,pressure:1)!
        }
        for plane in Plane.allCases {
            controller.draft=nil; controller.plane=plane;view.show(controller)
            let initial=view.tip
            let aim=initial + (plane == .yz ? V3(0,0.005,0) : V3(0.005,0,0))
            func cursor(_ v:V3)->CGPoint {
                let p=view.projectPoint(SCNVector3(v.x,v.y,v.z));return CGPoint(x:p.x,y:p.y)
            }
            view.mouseDown(with:event(.leftMouseDown,cursor(initial)))
            view.mouseDragged(with:event(.leftMouseDragged,cursor(aim)))
            view.mouseUp(with:event(.leftMouseUp,cursor(aim)))
            guard let d=controller.draft else {fatalError("Handle drag did not create a draft")}
            let fk=FR3.chain(d.angles)[7]
            let error=simd_distance(fk.apply(d.tool),aim)
            let orientation=(fk.r * FR3.chain(d.seed)[7].r.inverse).angle
            precondition(d.valid && error<0.0002 && min(orientation,2 * .pi-orientation)<0.0011)
            precondition(!controller.running && !controller.canFollow)
            print(plane.rawValue,"5 mm drag, FK residual (mm)",error*1000)
        }
        controller.setDelta(V3(-0.0753, 0.0055, 0))
        let before = controller.draft!.delta
        precondition(controller.draftTooFar && !controller.canFollow && controller.targetHint.contains("8 mm"))
        controller.shortenPreview()
        let after = controller.draft!.delta
        precondition(abs(simd_length(after) - 0.005) < 1e-10)
        precondition(simd_distance(simd_normalize(before), simd_normalize(after)) < 1e-9)
        precondition(!controller.running && !controller.canFollow)
        controller.directDrag = true
        controller.setDelta(before)
        precondition(abs(simd_length(controller.draft!.delta) - 0.008) < 1e-10)
        controller.moveHandle(before)
        precondition(controller.draft == nil && controller.pressed == nil)
        print("Direct drag clamps the target to 8 mm and cannot arm offline")
        print("Oversized target shortened to a 5 mm offline preview in the original direction")
    }
}

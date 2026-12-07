import SceneKit
import SwiftUI
import simd

private func point(_ p:V3)->SCNVector3 {SCNVector3(p.x,p.y,p.z)}
private func vector(_ p:SCNVector3)->V3 {V3(Double(p.x),Double(p.y),Double(p.z))}
private let mint=NSColor(red:0.30,green:0.98,blue:0.80,alpha:1)
private let amber=NSColor(red:1,green:0.63,blue:0.20,alpha:1)

/// The converter emits a fixed, documented PLY vertex/triangle layout.
private func loadLink(_ url:URL) throws -> SCNGeometry {
    let data=try Data(contentsOf:url,options:.mappedIfSafe)
    guard let end=data.prefix(2048).range(of:Data("end_header\n".utf8))?.upperBound,
          let header=String(data:data[..<end],encoding:.utf8) else {throw CocoaError(.fileReadCorruptFile)}
    func count(_ key:String)->Int? {
        header.split(separator:"\n").first{$0.hasPrefix("element "+key+" ")}.flatMap{Int($0.split(separator:" ").last!)}
    }
    guard let n=count("vertex"),let f=count("face"),end+n*28+f*13==data.count else {throw CocoaError(.fileReadCorruptFile)}
    let verts=data.subdata(in:end..<end+n*28)
    func source(_ semantic:SCNGeometrySource.Semantic,_ offset:Int)->SCNGeometrySource {
        SCNGeometrySource(data:verts,semantic:semantic,vectorCount:n,usesFloatComponents:true,componentsPerVector:3,
                          bytesPerComponent:4,dataOffset:offset,dataStride:28)
    }
    var colors = [SIMD4<Float>]()
    colors.reserveCapacity(n)
    for i in 0..<n {
        let k=i*28+24
        colors.append(SIMD4(Float(verts[k])/255, Float(verts[k+1])/255, Float(verts[k+2])/255, 1))
    }
    let colorData=colors.withUnsafeBytes{Data($0)}
    let colorSource=SCNGeometrySource(data:colorData,semantic:.color,vectorCount:n,usesFloatComponents:true,
                                      componentsPerVector:4,bytesPerComponent:4,dataOffset:0,dataStride:16)
    var indices=Data(count:f*12)
    indices.withUnsafeMutableBytes{out in data.withUnsafeBytes{input in
        for i in 0..<f {
            memcpy(out.baseAddress!+12*i,input.baseAddress!+end+n*28+13*i+1,12)
        }
    }}
    let geo=SCNGeometry(sources:[source(.vertex,0),source(.normal,12),colorSource],
                        elements:[SCNGeometryElement(data:indices,primitiveType:.triangles,primitiveCount:f,bytesPerIndex:4)])
    let m=SCNMaterial();m.lightingModel = .blinn;m.diffuse.contents=NSColor.white
    m.specular.contents=NSColor(white:0.30,alpha:1);m.shininess=0.26
    geo.materials=[m];return geo
}

private func wire(_ segments:[SCNVector3],_ color:NSColor)->SCNGeometry {
    let ix=Array(0..<Int32(segments.count))
    let g=SCNGeometry(sources:[SCNGeometrySource(vertices:segments)],elements:[SCNGeometryElement(indices:ix,primitiveType:.line)])
    let m=SCNMaterial();m.lightingModel = .constant;m.diffuse.contents=color;g.materials=[m];return g
}
enum Plane:String,CaseIterable {case xy="XY",xz="XZ",yz="YZ"
    var normal:V3{switch self{case .xy:return V3(0,0,1);case .xz:return V3(0,1,0);case .yz:return V3(1,0,0)}}
}
struct Draft {
    let seed:[Double],tool:V3,reference:V3?
    var delta:V3
    var angles:[Double]
    var valid:Bool
    var base:V3{FR3.chain(seed)[7].apply(tool)}
}
final class ArmView:SCNView {
    let cam=SCNNode(), handle=SCNNode(), origin=SCNNode(), leader=SCNNode()
    var links=[SCNNode]()
    var yaw = -0.92, elevation=0.39, scale=0.73
    var focus=V3(0,0,0.34)
    var last=CGPoint.zero, dragOrigin:V3?, dragStart:V3?, startDelta=V3.zero
    var ctl:Controller?
    var tip=V3.zero, plane=Plane.xy, viewReset=0
    var previousAngles:[Double]=[]
    var previousLine:[Double]=[]
    var lastConnection=""
    var loaded=false
    func prepare(_ root:URL) throws {
        scene=SCNScene();backgroundColor=NSColor(red:0.069,green:0.105,blue:0.14,alpha:1)
        antialiasingMode = .multisampling4X; preferredFramesPerSecond=30
        guard let world=scene?.rootNode else {return}
        for i in 0...7 {
            let n=SCNNode(geometry:try loadLink(root.appendingPathComponent("assets/fr3/link\(i).ply")))
            links.append(n);world.addChildNode(n)
        }
        var lines=[SCNVector3]()
        for i in -12...12 {
            let x=Double(i)*0.08
            lines += [point(V3(x,-0.96,-0.006)),point(V3(x,0.96,-0.006)),point(V3(-0.96,x,-0.006)),point(V3(0.96,x,-0.006))]
        }
        world.addChildNode(SCNNode(geometry:wire(lines,NSColor(white:0.26,alpha:0.70))))
        for (end,col) in [(V3(0.27,0,0),NSColor.systemRed),(V3(0,0.27,0),NSColor.systemGreen),(V3(0,0,0.18),NSColor.systemBlue)] {
            world.addChildNode(SCNNode(geometry:wire([point(.zero),point(end)],col)))
        }
        for (n,rad,color) in [(handle,0.019,mint),(origin,0.009,mint)] {
            let ball=SCNSphere(radius:rad);let m=SCNMaterial();m.lightingModel = .constant;m.diffuse.contents=color
            m.readsFromDepthBuffer=false;m.writesToDepthBuffer=false;ball.materials=[m]
            n.geometry=ball;n.renderingOrder=10;world.addChildNode(n)
        }
        world.addChildNode(leader)
        cam.camera=SCNCamera();cam.camera!.usesOrthographicProjection=true;cam.camera!.zNear=0.01;cam.camera!.zFar=8
        world.addChildNode(cam);pointOfView=cam
        for (p,intensity) in [(V3(1,-1,2),900.0),(V3(-1,1,1.5),650.0)] {
            let light=SCNNode();light.light=SCNLight();light.light!.type = .directional;light.light!.intensity=intensity*0.68
            light.position=point(p);light.look(at:point(.zero));world.addChildNode(light)
        }
        let ambient=SCNNode();ambient.light=SCNLight();ambient.light!.type = .ambient
        ambient.light!.intensity=160;world.addChildNode(ambient);loaded=true;updateCamera()
    }
    func updateCamera(){
        let eye=focus+1.8*V3(cos(elevation)*cos(yaw),cos(elevation)*sin(yaw),sin(elevation))
        cam.position=point(eye);cam.look(at:point(focus),up:SCNVector3(0,0,1),localFront:SCNVector3(0,0,-1))
        cam.camera?.orthographicScale=scale
    }
    func show(_ c:Controller){
        guard loaded else{return}
        ctl=c;plane=c.plane
        let q=c.directDrag ? c.modelAngles : (c.draft?.angles ?? c.modelAngles)
        let frames=FR3.chain(q), wrist=frames[7]
        let tool=c.draft?.tool ?? c.modelTool
        let reference=FR3.chain(c.modelAngles)[7].apply(c.modelTool)
        tip=c.draft.map{$0.base+$0.delta} ?? wrist.apply(tool)
        if previousAngles != q {
            for (i,node) in links.enumerated() {
                let f = i==0 ? Rigid() : frames[i]
                node.simdPosition=SIMD3<Float>(f.p);node.simdOrientation=simd_quatf(vector: SIMD4<Float>(f.r.vector))
            }
            previousAngles=q
        }
        handle.position=point(tip);origin.position=point(reference)
        handle.geometry?.firstMaterial?.diffuse.contents = c.draft == nil ? mint : amber
        origin.isHidden=c.draft==nil
        let line=[reference.x,reference.y,reference.z,tip.x,tip.y,tip.z]
        if line != previousLine{leader.geometry=wire([point(reference),point(tip)],amber);previousLine=line}
        leader.isHidden=c.draft==nil
        let connection=c.modelKey
        if lastConnection != connection || viewReset != c.viewReset {
            focus=(frames[3].p+wrist.p)*0.42;focus.z=0.34
            yaw = -0.92;elevation=0.39;scale=0.54;updateCamera();lastConnection=connection;viewReset=c.viewReset
        }
    }
    func intersection(_ p:CGPoint,at anchor:V3)->V3? {
        let a=vector(unprojectPoint(SCNVector3(p.x,p.y,0))), b=vector(unprojectPoint(SCNVector3(p.x,p.y,1)))
        let axis=plane.normal,d=b-a,den=simd_dot(d,axis)
        guard abs(den)>0.02 else{return nil}
        return a+d*(simd_dot(anchor-a,axis)/den)
    }
    override func mouseDown(with e:NSEvent){
        let p=convert(e.locationInWindow,from:nil);last=p;dragOrigin=nil
        let h=projectPoint(point(tip))
        if hypot(Double(p.x)-Double(h.x),Double(p.y)-Double(h.y))<24,let c=ctl,c.pressed==nil,
           let hit=intersection(p,at:tip){
            if c.directDrag {
                guard c.canJog, c.mode == "pose", NSApp.isActive else { return }
                c.draft=nil
            }
            c.beginDraft();dragOrigin=hit;dragStart=tip;startDelta=c.draft?.delta ?? .zero
        }
    }
    override func mouseDragged(with e:NSEvent){
        let p=convert(e.locationInWindow,from:nil)
        if let o=dragOrigin,let anchor=dragStart,let hit=intersection(p,at:anchor){
            let stale = ProcessInfo.processInfo.systemUptime - e.timestamp >= 0.20
            let released = NSEvent.pressedMouseButtons & 1 == 0
            if ctl?.directDrag == true && (!bounds.contains(p) || stale || released) {
                ctl?.endHandle()
            } else {
                ctl?.moveHandle(startDelta+hit-o)
            }
        }else if dragOrigin==nil{
            yaw -= Double(p.x-last.x)*0.009;elevation=max(0.09,min(1.40,elevation-Double(p.y-last.y)*0.008));updateCamera()
        }
        last=p
    }
    override func mouseUp(with e:NSEvent){if dragOrigin != nil { ctl?.endHandle() };dragOrigin=nil;dragStart=nil}
    override func scrollWheel(with e:NSEvent){
        scale=max(0.25,min(1.25,scale*exp(-Double(e.scrollingDeltaY)*0.012)));updateCamera()
    }
}
struct Workspace: NSViewRepresentable {
    @ObservedObject var c:Controller
    func makeNSView(context:Context)->ArmView {
        let v=ArmView()
        if let path=Bundle.main.object(forInfoDictionaryKey:"FrankaProjectRoot") as? String{
            do{try v.prepare(URL(fileURLWithPath:path))}
            catch{DispatchQueue.main.async{c.message="三维模型加载失败：" + error.localizedDescription}}
        }
        v.show(c);return v
    }
    func updateNSView(_ v:ArmView,context:Context){v.show(c)}
}

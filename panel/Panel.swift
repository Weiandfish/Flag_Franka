import SwiftUI
import AppKit
import Foundation
import Darwin
import simd

struct Sample: Decodable {
    let simulated: Bool
    let mode: String
    let fault, contact: Bool
    let q, dq, pose: [Double]
}
struct Event: Decodable {
    let event: String
    let state: Sample?
    let message: String?
}

final class Controller: ObservableObject {
    @Published var host = UserDefaults.standard.string(forKey:"FrankaSSHHost") ??
        (Bundle.main.object(forInfoDictionaryKey:"FrankaDefaultHost") as? String ?? "franka-nuc")
    @Published var live = false
    @Published var mode = "pose"
    @Published var armed = false
    @Published var running = false
    @Published var ready = false
    @Published var phase = "未连接"
    @Published var sample: Sample?
    @Published var message = "选择运行模式后连接 NUC。"
    @Published var pressed: String?
    @Published var readOnly = false
    private var child: Process?
    private var input: FileHandle?
    private var timer: Timer?
    private var pressID: String?
    private var generation = UUID()
    private var cancelling = false
    private var errorTail = ""
    private var receivedError = false
    private var lastSample = Date.distantPast

    @Published var directDrag = false
    @Published var plane = Plane.xy
    @Published var draft: Draft?
    @Published var viewReset = 0
    var modelKey:String { sample.map{$0.simulated ? "sim":"arm"} ?? "offline" }
    var modelAngles:[Double] {
        guard let s=sample else{return FR3.sample}
        if s.simulated && mode=="pose" {
            let d=V3(s.pose[0]-0.4,s.pose[1],s.pose[2]-0.4)
            return FR3.solve(s.q,tool:FR3.flange,delta:d).angles
        }
        return s.q
    }
    var measured:V3? { sample.map{V3($0.pose[0],$0.pose[1],$0.pose[2])} }
    var modelTool:V3 {
        guard sample?.simulated==false,let p=measured else{return FR3.flange}
        let last=FR3.chain(modelAngles)[7]
        return last.r.inverse.act(p-last.p)
    }
    func beginDraft(){
        guard draft==nil,pressed==nil else{return}
        let q=modelAngles
        draft=Draft(seed:q,tool:modelTool,reference:measured,delta:.zero,angles:q,valid:true)
    }
    func setDelta(_ value:V3){
        guard var d=draft,pressed==nil || pressed=="drag" else{return}
        let dist=simd_length(value)
        let limit = directDrag ? 0.008 : 0.18
        d.delta=dist>limit ? value*(limit/dist):value
        let ik=FR3.solve(d.seed,tool:d.tool,delta:d.delta)
        d.angles=ik.angles;d.valid=ik.valid;draft=d
    }
    func moveHandle(_ offset: V3) {
        guard directDrag else { setDelta(offset); return }
        guard let reference = draft?.reference, canJog, mode == "pose", NSApp.isActive else {
            endHandle(); return
        }
        setDelta(offset)
        guard let d = draft, d.valid else { endHandle(); return }
        if pressed == nil && simd_length(d.delta) > 0.00015 {
            guard let actual = measured, simd_distance(reference, actual) < 0.0008 else {
                endHandle(); return
            }
            let id = UUID().uuidString
            let goal = reference + d.delta
            send(["op":"drag", "id":id, "reference":[reference.x,reference.y,reference.z],
                  "xyz":[goal.x,goal.y,goal.z], "time":Date().timeIntervalSince1970])
            startPulse(id, label:"drag")
        }
    }

    func endHandle() {
        guard directDrag else { return }
        if pressed == "drag" { release() }
        draft = nil
    }
    static let targetLimit = 0.008000001  // metres, including rounding at 8 mm

    var draftTooFar: Bool {
        guard let d = draft else { return false }
        return simd_length(d.delta) > Self.targetLimit
    }

    func shortenPreview() {
        guard let d = draft, draftTooFar, pressed == nil else { return }
        setDelta(simd_normalize(d.delta) * 0.005)
    }

    var targetHint: String {
        guard let d = draft else { return "拖动末端或用 ± 设定目标，再按住执行。" }
        if pressed == "7/1" { return "正在发送目标，可在左下方查看末端位置反馈。" }
        if draftTooFar {
            return String(format: "当前 %.1f mm，超出单次 8 mm。可沿原方向缩短预览。", simd_length(d.delta) * 1000)
        }
        if !d.valid { return "逆运动学未收敛，请移动目标或缩短距离。" }
        if !running || readOnly { return "当前仅预览。选择末端模式并连接控制器后重新设定目标。" }
        if mode != "pose" { return "当前为关节点动。断开并选择末端模式后重新连接。" }
        if sample?.fault == true || sample?.contact == true { return "检测到故障或接触，请检查机器人状态。" }
        if !ready { return "请等待控制器就绪。" }
        if live && !armed { return "真机运动已关闭。现场确认后，在上方打开「启用真机运动」。" }
        guard let ref = d.reference, let p = measured else { return "请清除目标，并从最新反馈重新设定。" }
        if simd_distance(ref,p) >= 0.0008 { return "末端起点已改变。请清除目标后重新设定。" }
        if !canJog { return "正在等待最新状态反馈。" }
        let distance = simd_distance(ref + d.delta, p)
        if distance <= 0.00015 { return "距离小于执行阈值，可用 ± 微调 1 mm。" }
        if distance > Self.targetLimit { return "当前反馈到目标超过 8 mm，请缩短目标。" }
        return live ? "真机已启用。按住执行，松手减速停止。" : "模拟已就绪。按住执行可查看模拟反馈。"
    }

    var canFollow:Bool {
        guard canJog,mode=="pose",let d=draft,d.valid,!draftTooFar,let ref=d.reference,let p=measured else{return false}
        let distance=simd_distance(ref+d.delta,p)
        return distance>0.00015 && distance<=Self.targetLimit && simd_distance(ref,p)<0.0008
    }
    var canJog: Bool {
        running && ready && !cancelling && !readOnly && (!live || armed) &&
        sample?.fault == false && sample?.contact == false && Date().timeIntervalSince(lastSample) < 0.65
    }

    func connect(read: Bool = false) {
        guard child == nil else { return }
        guard let root = Bundle.main.object(forInfoDictionaryKey: "FrankaProjectRoot") as? String else {
            message = "请用项目中的启动脚本打开控制台。"; return
        }
        let work = URL(fileURLWithPath:root)
        let config = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent(".ssh/franka-panel/config")
        let proc = Process(), stdin = Pipe(), stdout = Pipe(), stderr = Pipe()
        proc.executableURL = URL(fileURLWithPath:"/usr/bin/python3")
        proc.arguments = ["-u", work.appendingPathComponent("panel/franka_panel.py").path,
                          "--host", host, "--mode", mode, "--ssh-config", config.path]
        if live { proc.arguments?.append("--live") }
        if read { proc.arguments?.append("--read") }
        var env = ProcessInfo.processInfo.environment
        env["SSH_ASKPASS"] = work.appendingPathComponent("panel/ssh-askpass").path
        env["SSH_ASKPASS_REQUIRE"] = "force"
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        proc.environment = env
        proc.standardInput = stdin; proc.standardOutput = stdout; proc.standardError = stderr
        draft=nil; UserDefaults.standard.set(host,forKey:"FrankaSSHHost")
        generation = UUID(); let id = generation
        child = proc; input = stdin.fileHandleForWriting
        cancelling = false; receivedError = false; errorTail = ""; sample = nil
        running = true; ready = false; armed = false; readOnly = read
        phase = "连接中"; message = "正在通过 SSH 连接 " + host
        do { try proc.run() } catch {
            child=nil; input=nil; running=false; phase="连接失败"; message=error.localizedDescription; return
        }
        DispatchQueue.global(qos:.utility).async {
            let all = stderr.fileHandleForReading.readDataToEndOfFile()
            let text = String(decoding:all.suffix(2048), as:UTF8.self).trimmingCharacters(in:.whitespacesAndNewlines)
            DispatchQueue.main.async {
                guard self.generation == id else {return}
                self.errorTail = text
                if self.receivedError && !text.isEmpty { self.message = text }
            }
        }
        DispatchQueue.global(qos:.userInitiated).async {
            var buffer = Data()
            while true {
                let chunk = stdout.fileHandleForReading.availableData
                if chunk.isEmpty { break }
                buffer.append(chunk)
                while let newline = buffer.firstIndex(of:10) {
                    let line = Data(buffer[..<newline])
                    buffer.removeSubrange(...newline)
                    if let e = try? JSONDecoder().decode(Event.self,from:line) {
                        DispatchQueue.main.async { if self.generation == id {self.handle(e)} }
                    }
                }
            }
            proc.waitUntilExit()
            DispatchQueue.main.async {
                guard self.generation == id else {return}
                self.cancelPulse(); self.ready=false; self.armed=false
                self.child=nil; self.input=nil; self.running=false
                if self.cancelling { self.phase = self.receivedError ? "停止回报异常" : "已断开" }
                else if proc.terminationStatus != 0 || self.receivedError {
                    self.phase="连接或控制异常"
                    if !self.errorTail.isEmpty {self.message=self.errorTail}
                } else if !read {self.phase="已断开"}
            }
        }
    }

    private func handle(_ e: Event) {
        if let s=e.state {sample=s; lastSample=Date()}
        switch e.event {
        case "ready":
            if !cancelling {
                ready=true; phase="就绪"
                message = live ? "启用真机运动后，可执行末端目标或按住方向键点动。" : "模拟会话就绪，可预览并执行目标或按住方向键点动。"
            }
        case "read":
            draft=nil
            phase="只读快照"; message="已读取真机状态。数值为本次采样，不随机器人更新。"
        case "moving": if !cancelling {phase=pressed == "drag" ? "拖动跟随中" : (pressed == "7/1" ? "前往目标" : "点动中"); message="松开鼠标即可减速停止。"}
        case "stopping":
            ready=false; cancelPulse(); phase="减速中"
        case "stopped":
            draft=nil
            ready=false; cancelPulse(); phase="已停稳"; message="NUC 已回报停止。"
        case "error":
            draft=nil
            cancelPulse(); armed=false; ready=false; receivedError=true; phase="异常"
            message=e.message ?? "NUC 连接失败"
        default: break
        }
    }

    private func send(_ obj:[String:Any]) {
        guard let handle=input, let data=try? JSONSerialization.data(withJSONObject:obj) else {return}
        do {try handle.write(contentsOf:data + Data([10]))}
        catch {cancelPulse(); ready=false; armed=false}
    }
    private func cancelPulse() {
        if pressed == "drag" { draft = nil }
        timer?.invalidate(); timer=nil; pressID=nil; pressed=nil
    }
    func begin(axis:Int, sign:Int) {
        guard canJog, pressID == nil, NSApp.isActive else {return}
        let id=UUID().uuidString
        if axis == 7 {
            guard canFollow,let d=draft,let ref=d.reference else{return}
            let goal=ref+d.delta
            send(["op":"target","id":id,"reference":[ref.x,ref.y,ref.z],"xyz":[goal.x,goal.y,goal.z],"time":Date().timeIntervalSince1970])
        } else {
            draft=nil
            send(["op":"begin","id":id,"axis":axis,"sign":sign,"time":Date().timeIntervalSince1970])
        }
        startPulse(id, label:"\(axis)/\(sign)")
    }

    private func startPulse(_ id:String, label:String) {
        pressID=id; pressed=label
        let t=Timer(timeInterval:0.045,repeats:true){[weak self] _ in
            guard let self=self, self.pressID == id else {return}
            guard self.canJog, NSApp.isActive, NSEvent.pressedMouseButtons & 1 != 0 else {
                self.release();return
            }
            var pulse: [String:Any] = ["op":"pulse","id":id,"time":Date().timeIntervalSince1970]
            if label == "drag" {
                guard let d = self.draft, d.valid, let ref = d.reference else { self.release(); return }
                let goal = ref + d.delta
                pulse["xyz"] = [goal.x,goal.y,goal.z]
            }
            self.send(pulse)
        }
        timer=t;RunLoop.main.add(t,forMode:.common)
    }
    func release() {
        guard pressID != nil else {return}
        cancelPulse(); ready=false; phase="减速中"
        send(["op":"release"])
    }
    func stop() {
        guard child != nil else {return}
        draft=nil; cancelling=true; armed=false; ready=false; cancelPulse(); phase="正在断开"
        send(["op":"quit"]);try? input?.close(); input=nil
    }
    func lostFocus() {
        endHandle()
        armed=false
        if pressed != nil {release()}
    }
}

let teal = Color(red:0.00,green:0.40,blue:0.38)
let ink = Color(red:0.10,green:0.18,blue:0.21)
let muted = Color(red:0.30,green:0.37,blue:0.39)

final class HoldView:NSView {
    var beginAction:()->Void = {}
    var endAction:()->Void = {}
    var enabled=true
    override func mouseDown(with event:NSEvent){if enabled {beginAction()}}
    override func mouseUp(with event:NSEvent){endAction()}
    override func mouseDragged(with event:NSEvent){
        if !bounds.contains(convert(event.locationInWindow,from:nil)){endAction()}
    }
    override func acceptsFirstMouse(for event:NSEvent?) -> Bool {false}
}
struct PressSurface:NSViewRepresentable {
    let enabled:Bool, begin:()->Void, end:()->Void
    func makeNSView(context:Context)->HoldView {HoldView()}
    func updateNSView(_ v:HoldView, context:Context) {v.enabled=enabled;v.beginAction=begin;v.endAction=end}
}
struct JogButton:View {
    @ObservedObject var c:Controller
    let axis:Int, sign:Int
    var body:some View {
        let active = c.pressed == "\(axis)/\(sign)"
        ZStack {
            RoundedRectangle(cornerRadius:6).fill(active ? teal : (c.canJog ? Color(red:0.87,green:0.93,blue:0.91) : Color.gray.opacity(0.10)))
            Image(systemName:sign>0 ? "plus" : "minus").font(.system(size:12,weight:.bold))
                .foregroundStyle(active ? .white : (c.canJog ? teal : .gray))
            PressSurface(enabled:c.canJog,begin:{c.begin(axis:axis,sign:sign)},end:{c.release()})
        }.frame(width:46,height:28).help("按住点动，松开停止")
    }
}

#if !STUDIO_TEST
@main struct FrankaPanelApp:App {
    init(){signal(SIGPIPE,SIG_IGN)}
    var body:some Scene {
        Window("Franka 控制台",id:"main"){Panel()}.defaultSize(width:1120,height:730)
    }
}

#endif

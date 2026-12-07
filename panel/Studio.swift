import SwiftUI
import simd

private let paper=Color(red:0.95,green:0.95,blue:0.93)
private let line=Color.black.opacity(0.11)
private let marine=Color(red:0.07,green:0.105,blue:0.14)
private let orange=Color(red:0.99,green:0.62,blue:0.20)

private func mono(_ text:String,_ size:CGFloat=11)->some View{
    Text(text).font(.system(size:size,weight:.medium,design:.monospaced)).monospacedDigit()
}
struct Panel: View {
    @StateObject var c=Controller()
    func value(_ i:Int)->String {
        guard let s=c.sample else{return "—"}
        return String(format:"%.1f",s.pose[i]*1000)
    }
    var header:some View {
        HStack(spacing:13){
            Image(systemName:"move.3d").font(.system(size:24,weight:.semibold)).foregroundStyle(teal)
                .frame(width:42,height:42).background(.white,in:RoundedRectangle(cornerRadius:11))
            VStack(alignment:.leading,spacing:1){
                Text("Franka Studio").font(.system(size:27,weight:.bold)).tracking(-1)
                Text("机械臂控制台").font(.caption).foregroundStyle(muted)
            }
            Spacer()
            Circle().fill(c.ready ? teal:.gray).frame(width:7,height:7)
            Text(c.phase).font(.callout.bold())
            Button {c.stop()} label:{Label("停止并断开",systemImage:"stop.fill")}
                .buttonStyle(.borderedProminent).tint(Color(red:0.66,green:0.18,blue:0.15)).disabled(!c.running)
                .keyboardShortcut(.escape,modifiers:[])
        }
    }
    var viewport:some View {
        ZStack {
            Workspace(c:c)
            VStack(alignment:.leading){
                HStack(alignment:.top){
                    VStack(alignment:.leading,spacing:4){
                        mono("FR3   /   7 DOF",12).foregroundStyle(.white)
                        Text(c.draft != nil && !c.directDrag ? "目标姿态预览" : (c.sample == nil ? "离线模型" : (c.sample!.simulated ? "模拟关节姿态":"实测关节姿态")))
                            .font(.caption).foregroundStyle(.white.opacity(0.72))
                    }
                    Spacer()
                    Button{c.viewReset += 1}label:{Image(systemName:"viewfinder").padding(6)}
                        .buttonStyle(.plain).foregroundStyle(.white).help("恢复视角")
                }
                Spacer()
                HStack {
                    Circle().fill(Color(red:0.30,green:0.98,blue:0.80)).frame(width:7,height:7)
                    Text("末端").font(.caption.bold())
                    if c.draft != nil{Circle().fill(orange).frame(width:7,height:7);Text("目标").font(.caption.bold())}
                    Spacer()
                    Text(c.directDrag ? "按住末端拖动 · 松手停止" : "拖动光点设定目标 · 拖空白旋转 · 滚动缩放").font(.caption)
                }.foregroundStyle(.white.opacity(0.82)).padding(9).background(marine.opacity(0.90),in:Capsule())
            }.padding(16)
        }.clipShape(RoundedRectangle(cornerRadius:14))
    }
    var feedback:some View {
        HStack(spacing:16){
            VStack(alignment:.leading,spacing:5){Text(c.sample?.simulated == false ? "实测末端位置" : "末端位置").font(.headline);mono("BASE / mm",10).foregroundStyle(muted)}
            Divider().frame(height:33)
            ForEach(0..<3,id:\.self){i in
                VStack(alignment:.leading,spacing:1){mono(["X","Y","Z"][i],10).foregroundStyle(muted);mono(value(i),20)}
                if i<2 {Spacer(minLength:0)}
            }
            Spacer(minLength:0)
        }.padding(14).background(.white,in:RoundedRectangle(cornerRadius:10))
    }
    var connection:some View {
        VStack(alignment:.leading,spacing:9){
            HStack{Label("连接",systemImage:"point.3.connected.trianglepath.dotted").font(.headline);Spacer()
                Picker("",selection:$c.live){Text("模拟").tag(false);Text("真机").tag(true)}
                    .labelsHidden().pickerStyle(.segmented).frame(width:110).disabled(c.running)}
            TextField("user@NUC 或 SSH 别名",text:$c.host).textFieldStyle(.roundedBorder).disabled(c.running)
            HStack{Button("读取真机"){c.connect(read:true)};Button("连接控制器"){c.connect()}.buttonStyle(.borderedProminent).tint(teal)}
                .disabled(c.running)
            if c.live {
                Toggle("启用真机运动",isOn:$c.armed).toggleStyle(.switch).controlSize(.mini)
                    .disabled(!c.running || !c.ready || c.readOnly)
            }
        }
    }
    var draftControls:some View {
        let d=c.draft?.delta ?? .zero
        return VStack(alignment:.leading,spacing:8){
            HStack{Text("末端目标").font(.headline);Spacer()
                Button("清除"){c.draft=nil}.buttonStyle(.plain).foregroundStyle(teal).disabled(c.draft==nil || c.pressed != nil)}
            Picker("末端交互", selection:$c.directDrag) {
                Text("预览目标").tag(false)
                Text("拖动控制").tag(true)
            }.labelsHidden().pickerStyle(.segmented).disabled(c.pressed != nil || c.mode != "pose")
            HStack{Text("拖动平面").font(.caption).foregroundStyle(muted)
                Picker("",selection:$c.plane){ForEach(Plane.allCases,id:\.self){Text($0.rawValue).tag($0)}}
                    .labelsHidden().pickerStyle(.segmented)}
            if c.directDrag {
                Text(!c.running ? "选择末端模式并连接控制器。" : (c.live && !c.armed ? "请先打开「启用真机运动」。" : "按住绿色末端沿所选平面拖动，松手减速。单次行程 8 mm，最高 3 mm/s。"))
                    .font(.caption).foregroundStyle(muted).fixedSize(horizontal:false, vertical:true)
            } else {
                HStack{ForEach(0..<3,id:\.self){i in
                    VStack(alignment:.leading,spacing:3){
                        mono(["ΔX","ΔY","ΔZ"][i],10).foregroundStyle(muted)
                        mono(String(format:"%+.1f",d[i]*1000),15)
                        HStack(spacing:7){ForEach([-1,1],id:\.self){sign in
                            Button{c.beginDraft();var v=c.draft?.delta ?? .zero;v[i]+=Double(sign)*0.001;c.setDelta(v)}
                            label:{Image(systemName:sign>0 ? "plus":"minus").frame(width:17)}.buttonStyle(.borderless)
                        }}
                    }.frame(maxWidth:.infinity,alignment:.leading)
                }}.padding(8).background(paper,in:RoundedRectangle(cornerRadius:6)).disabled(c.pressed != nil)
                ZStack{
                    RoundedRectangle(cornerRadius:7).fill(c.canFollow ? orange:paper)
                    Label(c.pressed == "7/1" ? "正在前往目标 · 松手停止" : "按住前往目标",systemImage:"hand.point.up.left.fill").font(.callout.bold()).foregroundStyle(c.canFollow ? ink:muted)
                    PressSurface(enabled:c.canFollow,begin:{c.begin(axis:7,sign:1)},end:{c.release()})
                }.frame(height:30)
                Text(c.targetHint)
                    .font(.caption).foregroundStyle(muted).fixedSize(horizontal:false,vertical:true)
                if c.draftTooFar {
                    Button("沿原方向缩短预览至 5 mm") { c.shortenPreview() }
                        .disabled(c.pressed != nil)
                }
            }
        }
    }
    var jog:some View {
        VStack(alignment:.leading,spacing:3){
            HStack{Text("轴点动").font(.headline);Spacer()
                Picker("",selection:$c.mode){Text("关节").tag("joint");Text("末端").tag("pose")}
                    .labelsHidden().pickerStyle(.segmented).frame(width:113).disabled(c.running)}
            ForEach(0..<(c.mode=="joint" ? 7:6),id:\.self){i in HStack{
                mono(c.mode=="joint" ? "J\(i+1)" : ["X","Y","Z","Rx","Ry","Rz"][i],12).frame(width:30,alignment:.leading)
                Spacer()
                if c.mode=="joint",let s=c.sample {mono(String(format:"%.1f°",s.q[i]*180 / .pi))}
                else {Text(c.mode=="joint" ? "—" : (i<3 ? "平移":"旋转")).font(.caption).foregroundStyle(muted)}
                JogButton(c:c,axis:i,sign:-1);JogButton(c:c,axis:i,sign:1)
            }}
        }
    }
    var body:some View {
        VStack(alignment:.leading,spacing:13){
            header
            HStack(alignment:.top,spacing:14){
                VStack(spacing:10){viewport;feedback
                    HStack(spacing:13){mono("FCI").foregroundStyle(muted);mono(c.sample?.mode.uppercased() ?? "—")
                        Divider().frame(height:12)
                        Text(c.sample.map{$0.contact ? "检测到接触":"无接触"} ?? "接触 —")
                        Text(c.sample.map{$0.fault ? "有故障":"无故障"} ?? "故障 —")
                        Spacer()
                        if let s=c.sample{mono(s.pose.suffix(4).map{String(format:"%.2f",$0)}.joined(separator:" "),10).help("四元数 xyzw")}
                    }.font(.caption).padding(.horizontal,3)
                }
                ScrollView{
                    VStack(alignment:.leading,spacing:13){connection;Divider();draftControls;Divider();jog}
                        .padding(15).frame(maxWidth:.infinity,alignment:.topLeading)
                }.frame(width:258).background(.white,in:RoundedRectangle(cornerRadius:12))
            }
            Text(c.message).font(.caption).foregroundStyle(muted).lineLimit(2).textSelection(.enabled)
        }.padding(18).background(paper).foregroundStyle(ink).preferredColorScheme(.light)
        .frame(minWidth:880,minHeight:600)
        .onChange(of:c.directDrag){c.draft=nil}
        .onChange(of:c.mode){c.draft=nil; c.directDrag=false}.onChange(of:c.live){c.draft=nil}
        .onReceive(NotificationCenter.default.publisher(for:NSApplication.didResignActiveNotification)){_ in c.lostFocus()}
        .onReceive(NotificationCenter.default.publisher(for:NSWindow.didResignKeyNotification)){_ in c.lostFocus()}
        .onReceive(NotificationCenter.default.publisher(for:NSApplication.willTerminateNotification)){_ in c.stop()}
        .onDisappear{c.stop()}
    }
}

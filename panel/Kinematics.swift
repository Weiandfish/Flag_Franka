import Foundation
import simd

typealias V3 = SIMD3<Double>

struct Rigid {
    var p = V3.zero
    var r = simd_quatd(angle: 0, axis: V3(0,0,1))
    func apply(_ v: V3) -> V3 { p + r.act(v) }
}

/// FR3 joint origins from franka_description/robots/fr3/kinematics.yaml.
enum FR3 {
    static let sample = [0.0, -0.62, 0.12, -2.15, 0.0, 1.6, 0.55]
    static let translations = [V3(0,0,0.333), .zero, V3(0,-0.316,0), V3(0.0825,0,0),
                               V3(-0.0825,0.384,0), .zero, V3(0.088,0,0)]
    static let rolls = [0.0,-1,1,1,-1,1,1].map { $0 * Double.pi / 2 }
    static let bounds = [(-2.70,2.70),(-1.75,1.75),(-2.85,2.85),(-3.0,-0.16),(-2.75,2.75),(0.55,4.45),(-3.0,3.0)]
    static let flange = V3(0,0,0.107)

    static func chain(_ q: [Double]) -> [Rigid] {
        var frames = [Rigid()]
        for i in 0..<7 {
            let last = frames[i]
            frames.append(Rigid(p:last.apply(translations[i]), r:last.r *
                simd_quatd(angle:rolls[i],axis:V3(1,0,0)) * simd_quatd(angle:q[i],axis:V3(0,0,1))))
        }
        return frames
    }

    static func solve(_ seed:[Double], tool:V3, delta:V3) -> (angles:[Double], valid:Bool) {
        let start = chain(seed)[7]
        let goal = start.apply(tool) + delta
        var q=seed
        for _ in 0..<60 {
            let frames=chain(q), wrist=frames[7], tip=wrist.apply(tool)
            let dp=goal-tip
            var rotation=start.r*wrist.r.inverse
            if rotation.real < 0 { rotation=simd_quatd(vector:-rotation.vector) }
            let dr=rotation.imag * (simd_length(rotation.imag)>1e-9 ? rotation.angle/simd_length(rotation.imag) : 2)
            if simd_length(dp)<0.00015 && simd_length(dr)<0.001 {return(q,true)}
            let err=[dp.x,dp.y,dp.z,dr.x,dr.y,dr.z]
            var jac=Array(repeating:Array(repeating:0.0,count:7),count:6)
            for i in 0..<7 {
                let axis=frames[i+1].r.act(V3(0,0,1)), v=simd_cross(axis,tip-frames[i+1].p)
                for k in 0..<3 {jac[k][i]=v[k];jac[k+3][i]=axis[k]}
            }
            // Damped least squares, solve the 6x6 SPD system by elimination.
            var a=Array(repeating:Array(repeating:0.0,count:7),count:6)
            for i in 0..<6 {
                for j in 0..<6 { a[i][j]=(0..<7).reduce(i==j ? 0.0004 : 0){$0+jac[i][$1]*jac[j][$1]} }
                a[i][6]=err[i]
            }
            for i in 0..<6 {
                let pivot=a[i][i]
                for j in i...6 {a[i][j] /= pivot}
                for k in 0..<6 where k != i {
                    let scale=a[k][i]
                    for j in i...6 {a[k][j] -= scale*a[i][j]}
                }
            }
            for j in 0..<7 {
                let step=(0..<6).reduce(0.0){$0+jac[$1][j]*a[$1][6]}
                q[j]=min(bounds[j].1,max(bounds[j].0,q[j]+min(0.09,max(-0.09,step))))
            }
        }
        return(q,false)
    }
}

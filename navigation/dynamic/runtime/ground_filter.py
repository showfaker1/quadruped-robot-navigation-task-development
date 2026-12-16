"""Front LiDAR ground classification for the *global marking branch only*.

Input contract: packed XYZ from the acrylic Lite3 WLR-722 cropper, metres in
vanjee_lidar. Preserve every point on weak evidence. This has no control output.
"""
import math
import numpy as np

IN = "/lite3_nav/obstacle_cloud"
OUT = "/lite3_nav/global_obstacles"
FRAME = "vanjee_lidar"


def classify(points):
    """Return keep mask and fit evidence. Mount prior is specific to this rig."""
    p = np.asarray(points)
    if p.ndim != 2 or p.shape[1] != 3 or not np.isfinite(p).all():
        raise ValueError("expected finite Nx3 XYZ")
    keep = np.ones(len(p), bool)
    def retain(reason):
        return keep, {"status": reason, "removed": 0}
    x,y,z = p.T
    r2 = x*x+y*y
    # Only low returns in the measured field of view; do not extrapolate beyond 4 m.
    candidates = ((x >= 0) & (r2 > .65**2) & (r2 <= 4.0**2)
                  & (np.abs(z - (.108*x - .435)) < .055 + .079*np.sqrt(r2)))
    q = p[candidates].astype(np.float64, copy=False)
    if len(q) < 120:
        return retain("insufficient")
    # Fixed seed makes the same cloud yield the same result in bag replay.
    rng = np.random.default_rng(722)
    a,b,c = q[rng.integers(0, len(q), size=(3,128))]
    norm = np.cross(b-a,c-a)
    good = np.abs(norm[:,2]) > .18
    norm = norm[good]
    a = a[good]
    sl = -norm[:,:2]/norm[:,2,None]
    bias = a[:,2] - (sl*a[:,:2]).sum(axis=1)
    def credible(u,v,w):
        return (np.abs(u-.108) <= .083) & (np.abs(v) <= .08) & (np.abs(w+.435) <= .042)
    good = credible(sl[:,0], sl[:,1], bias)
    models = np.column_stack((sl[good],bias[good]))
    if not len(models):
        return retain("no_plausible_plane")
    s = q[::max(1,math.ceil(len(q)/640))]
    error = s[:,2,None]-s[:,0,None]*models[:,0]-s[:,1,None]*models[:,1]-models[:,2]
    beta = models[np.argmax((np.abs(error) < .013).sum(axis=0))]
    for band in (.019,.014,.012):
        inliers = np.abs(q[:,2]-(q[:,0]*beta[0]+q[:,1]*beta[1]+beta[2])) < band
        u = q[inliers]
        if len(u)<100 or len(u)<.27*len(q):
            return retain("weak_consensus")
        X = np.column_stack((u[:,:2],np.ones(len(u))))
        beta,_,rank,_ = np.linalg.lstsq(X,u[:,2],rcond=None)
        if rank != 3 or not credible(*beta):
            return retain("bad_fit")
    # Reject scattered or nearly collinear support, and planes hiding a lower floor.
    if np.linalg.eigvalsh(np.cov(u[:,:2].T))[0] < .025:
        return retain("narrow_support")
    cells = np.floor(u[:,:2]/.25).astype(int)
    if len(np.unique(cells[:,0]*64+cells[:,1])) < 14:
        return retain("poor_coverage")
    residual = q[:,2]-(q[:,0]*beta[0]+q[:,1]*beta[1]+beta[2])
    if np.count_nonzero((residual < -.026)&(residual > -.12)) > .12*len(u):
        return retain("lower_surface")
    # Suppress near-surface samples only where supported locally by the fit.
    # One isolated inlier must not certify its own neighborhood as ground.
    i,j = cells[:,0]+2,cells[:,1]+19
    counts = np.bincount(i*38+j, minlength=22*38).reshape(22,38)
    supported = np.zeros_like(counts)
    for dx in (-1,0,1):
        for dy in (-1,0,1):
            supported[1:-1,1:-1] += counts[1+dx:21+dx,1+dy:37+dy]
    idx = np.floor(q[:,:2]/.25).astype(int)
    ground = ((residual >= -.021)&(residual <= .016)&
              (supported[idx[:,0]+2,idx[:,1]+19]>=6))
    if ground.sum() == len(p):
        return retain("no_other_returns")
    keep[candidates] = ~ground
    return keep, {"status":"fit", "plane":beta.tolist(), "support":len(u),
                  "removed":int(ground.sum())}


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    class Ground(Node):
        def __init__(self):
            super().__init__("lite3_global_ground_filter")
            self.pub = self.create_publisher(PointCloud2, OUT, 2)
            self.create_subscription(PointCloud2, IN, self.cloud, qos_profile_sensor_data)
            self.frames = 0
        def cloud(self, msg):
            desc = [(f.name,f.offset,f.datatype,f.count) for f in msg.fields]
            if (msg.header.frame_id != FRAME or msg.height!=1 or msg.width==0 or
                msg.point_step!=12 or msg.row_step!=msg.width*12 or
                len(msg.data)!=msg.row_step or
                desc!=[(k,i*4,PointField.FLOAT32,1) for i,k in enumerate("xyz")]):
                self.get_logger().error("Unexpected cloud layout; no global output", throttle_duration_sec=2)
                return
            try:
                p = np.frombuffer(msg.data, dtype=">f4" if msg.is_bigendian else "<f4").reshape(-1,3)
                mask,info = classify(p)
            except (ValueError, np.linalg.LinAlgError, FloatingPointError):
                self.get_logger().error("Invalid scan; no global output", throttle_duration_sec=2)
                return
            if info["removed"]:
                msg.data = p[mask].tobytes()
                msg.width = int(mask.sum())
                msg.row_step = msg.width*12
            self.pub.publish(msg)
            self.frames += 1
            if self.frames%100 == 1:
                self.get_logger().info(f"frames={self.frames} {info}")
    rclpy.init()
    n=Ground()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

// The host owns IK and trajectories. Epochs discard pre-clutch replies.
export class MotionClient {
  constructor(onState, onDisconnect, onError = () => {}, path = '/ws') {
    this.onState = onState; this.onDisconnect = onDisconnect; this.onError = onError;
    this.epoch = 0; this.sequence = 0; this.mode = 'hold'; this.lastSend = 0;
    this.solver = ''; this.ready = false;
    this.modeName = 'simulation'; this.hardware = null;
    this.path = path;
  }
  connect() {
    return new Promise((resolve, reject) => {
      this.ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}${this.path}`);
      const timer = setTimeout(() => { this.ws.close(); reject(new Error('Motion backend timed out')); }, 8000);
      this.ws.onmessage = event => {
        const message = JSON.parse(event.data);
        if (message.type === 'error') { this.onError(message.message); return; }
        if (message.type !== 'state') return;
        if (!this.ready) { this.ready = true; clearTimeout(timer); resolve(); }
        this.solver = message.solver;
        this.modeName = message.mode || 'simulation';
        this.hardware = message.hardware || null;
        if (message.epoch < this.epoch) return;
        if (message.epoch > this.epoch) {
          this.epoch = message.epoch; this.mode = 'hold';
          this.onDisconnect(message.status);
        }
        this.onState(message);
      };
      this.heartbeat = setInterval(() => { if (this.ready && this.modeName === 'real') this.send('heartbeat'); }, 100);
      this.ws.onclose = () => { clearTimeout(timer); clearInterval(this.heartbeat); this.ready = false; this.mode = 'hold'; this.onDisconnect('Motion connection lost — reload page'); reject(new Error('Motion backend disconnected')); };
      this.ws.onerror = () => reject(new Error('Cannot connect to the motion backend'));
    });
  }
  send(type, extra = {}) {
    if (!this.ready || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({type, epoch: this.epoch, seq: ++this.sequence, ...extra}));
  }
  follow(pose, closure) {
    if (!this.ready) return;
    this.mode = 'target';
    const now = performance.now();
    // Send every tracked XR frame up to the server's configured control rate.
    const targetHz=this.hardware?.control_hz||100;
    if (now-this.lastSend < 1000/targetHz) return;
    this.lastSend = now;
    this.send('target', {position: pose.position.toArray(), quaternion: pose.quaternion.toArray(), closure});
  }
  hold(force = false, reason = 'Controller grip released') {
    if (this.mode === 'hold' && !force) return;
    this.epoch++; this.mode = 'hold'; this.send('hold', {reason: String(reason).slice(0, 240)});
  }
  recenterDisplay(reason) {
    this.send('display_recenter',{reason:String(reason).slice(0,240)});
  }
  reset() { this.epoch++; this.mode = 'hold'; this.send('reset', {closure:0}); }
  gripper(closure) {
    const now=performance.now();
    const targetHz=this.hardware?.control_hz||100;
    if (this.lastGripperSend!==undefined && now-this.lastGripperSend<1000/targetHz) return;
    this.lastGripperSend=now;this.send('gripper', {closure});
  }
  arm() { this.epoch++; this.mode = 'hold'; this.send('arm'); }
  resetPose() { this.epoch++; this.mode = 'hold'; this.send('reset_pose'); }
  openGripper() { this.epoch++; this.mode = 'hold'; this.send('open_gripper'); }
  disarm(reason = 'Operator selected Stop teleop') { this.epoch++; this.mode = 'hold'; this.send('disarm', {reason}); }
  clearEstop() {
    this.epoch++; this.mode = 'hold';
    this.send('clear_estop', {arm_supported:true, area_clear:true});
    return this.sequence;
  }
  disconnect() {
    clearInterval(this.heartbeat);
    this.ready = false;
    if (this.ws) { this.ws.onclose = null; this.ws.onmessage = null; this.ws.close(); }
  }
}

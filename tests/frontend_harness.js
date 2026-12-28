// Runs the page's own script outside a browser. Reads a list of XR frames from
// stdin and prints, for each frame, the pose message sent to the server or null.
//
// Frame: {
//   head: x position of the viewer,
//   sources: [{ id, x (null = no pose), buttons (omit = no gamepad), handedness, targetRayMode }],
//   blurred: a system menu is open, so the browser hides the controllers without an event,
//   phoneMove: state of the phone UI's move button,
//   dt: milliseconds since the previous frame (default 20),
//   restart: end the session and start a new one before this frame,
// }
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const html = fs.readFileSync(path.join(__dirname, '..', 'teleop', 'index.html'), 'utf8');
const pageScript = html.match(/<script>([\s\S]*)<\/script>/)[1];
const frames = JSON.parse(fs.readFileSync(0, 'utf8'));

const transform = (x) => ({ position: { x, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } });
const settle = () => new Promise((resolve) => setImmediate(resolve));

const phoneUI = {
    move: false,
    addEventListener() { },
    updateServerDiagnostics() { },
    updateLocalStats() { },
    isMotionEnabled() { return this.move; },
    isGripperEngaged: () => false,
    isReservedButtonAActive: () => false,
    isReservedButtonBActive: () => false,
    getScale: () => 1.0,
};
const startButton = { addEventListener: (type, listener) => { startButton.click = listener; } };
const elements = { '#teleop-ui': phoneUI, '#start-button': startButton };

let socket;
class FakeWebSocket {
    constructor() {
        this.sent = [];
        socket = this;
    }
    send(text) { this.sent.push(JSON.parse(text)); }
}
FakeWebSocket.OPEN = FakeWebSocket.prototype.readyState = 1;

class FakeSession {
    constructor() {
        this.inputSources = [];
        this.connected = [];
        this.objects = {};
        this.listeners = {};
    }
    addEventListener(type, listener) { this.listeners[type] = listener; }
    updateRenderState() { }
    requestReferenceSpace() { return Promise.resolve({}); }
    requestAnimationFrame(callback) { this.callback = callback; }

    runFrame(frame, time) {
        // Like a browser: the same source stays the same object while it is connected.
        const objects = {};
        const connected = (frame.sources || []).map((source) => {
            const object = this.objects[source.id] || { targetRaySpace: {} };
            object.handedness = source.handedness || 'right';
            object.targetRayMode = source.targetRayMode || 'tracked-pointer';
            object.targetRaySpace.x = source.x;
            object.gamepad = source.buttons
                ? { buttons: source.buttons.map((pressed) => ({ pressed: !!pressed })), axes: [0, 0] }
                : null;
            return objects[source.id] = object;
        });
        const changed = connected.length !== this.connected.length
            || connected.some((source, i) => source !== this.connected[i]);
        this.objects = objects;
        this.connected = connected;
        this.inputSources = frame.blurred ? [] : connected;
        if (changed) this.listeners.inputsourceschange();

        this.callback(time, {
            getPose: ({ x }) => (x === null ? null : { transform: transform(x) }),
            getViewerPose: () => ({ views: [{ transform: transform(frame.head) }] }),
        });
    }
}

let session;
vm.runInNewContext(pageScript, {
    console: { log() { }, error() { } },
    document: {
        querySelector: (selector) => elements[selector] || { style: {} },
        createElement: () => ({ getContext: () => ({}) }),
    },
    navigator: { xr: { requestSession: () => Promise.resolve(session = new FakeSession()) } },
    performance: { now: () => 0 },
    setTimeout() { },
    WebSocket: FakeWebSocket,
    window: { location: { protocol: 'https:', host: 'localhost' } },
    XRWebGLLayer: class { },
});

(async () => {
    socket.onopen();
    startButton.click();
    await settle();

    let time = 0;
    const result = [];
    for (const frame of frames) {
        if (frame.restart) {
            session.listeners.end();
            startButton.click();
            await settle();
        }
        phoneUI.move = !!frame.phoneMove;
        time += frame.dt || 20;
        socket.sent = [];
        session.runFrame(frame, time);
        result.push(socket.sent.length ? socket.sent[0].data : null);
    }
    console.log(JSON.stringify(result));
})();

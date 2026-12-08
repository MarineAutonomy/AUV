import ROSLIB from "roslib";

const DEFAULT_SERVICE_TIMEOUT_MS = 8_000;
const DEFAULT_CONNECT_TIMEOUT_MS = 4_000;

/** Wait until the rosbridge WebSocket is up (or already connected). */
export function waitUntilRosConnected(
  ros: any,
  timeoutMs = DEFAULT_CONNECT_TIMEOUT_MS
): Promise<void> {
  return new Promise((resolve, reject) => {
    if (!ros) {
      reject(new Error("no rosbridge handle"));
      return;
    }
    if (ros.isConnected) {
      resolve();
      return;
    }

    let done = false;
    const finish = (ok: boolean, err?: Error) => {
      if (done) return;
      done = true;
      window.clearTimeout(timer);
      if (ok) resolve();
      else reject(err ?? new Error("rosbridge not connected"));
    };

    const timer = window.setTimeout(() => {
      finish(false, new Error("rosbridge connect timeout"));
    }, timeoutMs);

    ros.on("connection", () => finish(true));
    // Race: connected between the isConnected check and listener attach.
    if (ros.isConnected) finish(true);
  });
}

function callRosapiService<TResp>(
  ros: any,
  name: string,
  serviceType: string,
  request: Record<string, unknown>,
  timeoutMs = DEFAULT_SERVICE_TIMEOUT_MS
): Promise<TResp> {
  return new Promise((resolve, reject) => {
    try {
      const timer = window.setTimeout(() => {
        reject(new Error(`${name} timeout`));
      }, timeoutMs);

      const svc = new ROSLIB.Service({ ros, name, serviceType });
      const req = new ROSLIB.ServiceRequest(request);
      svc.callService(
        req,
        (resp: TResp) => {
          window.clearTimeout(timer);
          resolve(resp);
        },
        (err: unknown) => {
          window.clearTimeout(timer);
          reject(new Error(typeof err === "string" ? err : `${name} failed`));
        }
      );
    } catch (e) {
      reject(e);
    }
  });
}

export async function getTopicTypeViaRosapi(ros: any, topic: string): Promise<string> {
  await waitUntilRosConnected(ros);
  const resp = await callRosapiService<{ type?: string }>(
    ros,
    "/rosapi/topic_type",
    "rosapi_msgs/srv/TopicType",
    { topic }
  );
  const t = String(resp?.type ?? "");
  if (!t) throw new Error("topic type not found");
  return t;
}

export async function getTopicsViaRosapi(ros: any): Promise<string[]> {
  await waitUntilRosConnected(ros);
  const resp = await callRosapiService<{ topics?: string[] }>(
    ros,
    "/rosapi/topics",
    "rosapi_msgs/srv/Topics",
    {}
  );
  const topics = Array.isArray(resp?.topics) ? resp.topics.map(String) : [];
  return topics.filter(Boolean).sort();
}

export async function getNodesViaRosapi(ros: any): Promise<string[]> {
  await waitUntilRosConnected(ros);
  const resp = await callRosapiService<{ nodes?: string[] }>(
    ros,
    "/rosapi/nodes",
    "rosapi_msgs/srv/Nodes",
    {}
  );
  const nodes = Array.isArray(resp?.nodes) ? resp.nodes.map(String) : [];
  return nodes.filter(Boolean).sort();
}

export async function getRosGraphViaRosapi(
  ros: any
): Promise<{ topics: string[]; nodes: string[] }> {
  await waitUntilRosConnected(ros);
  const [topicsResp, nodesResp] = await Promise.all([
    callRosapiService<{ topics?: string[] }>(ros, "/rosapi/topics", "rosapi_msgs/srv/Topics", {}),
    callRosapiService<{ nodes?: string[] }>(ros, "/rosapi/nodes", "rosapi_msgs/srv/Nodes", {})
  ]);
  const topics = (Array.isArray(topicsResp?.topics) ? topicsResp.topics.map(String) : [])
    .filter(Boolean)
    .sort();
  const nodes = (Array.isArray(nodesResp?.nodes) ? nodesResp.nodes.map(String) : [])
    .filter(Boolean)
    .sort();
  return { topics, nodes };
}

/** True when rosapi reports ≥1 publisher on the topic (replaces SSH `ros2 topic info`). */
export async function topicHasPublishersViaRosapi(ros: any, topic: string): Promise<boolean> {
  await waitUntilRosConnected(ros);
  const resp = await callRosapiService<{ publishers?: string[] }>(
    ros,
    "/rosapi/publishers",
    "rosapi_msgs/srv/Publishers",
    { topic }
  );
  return Array.isArray(resp?.publishers) && resp.publishers.length > 0;
}

/** ROS2 `pkg/msg/Msg` → roslib-style `pkg/Msg`. */
export function normalizeRoslibMessageType(t: string): string {
  return t.replace(/^([^/]+)\/msg\/([^/]+)$/, "$1/$2");
}

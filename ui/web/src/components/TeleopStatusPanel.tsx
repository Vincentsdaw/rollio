import { useEffect, useState } from "react";
import type { TeleopStatusMessage } from "../lib/protocol";
import { teleopSummary } from "../lib/teleop-status";

export function TeleopStatusPanel({groups, connected, compact = false}: {groups: TeleopStatusMessage[]; connected: boolean; compact?: boolean}) {
  const [now, setNow] = useState(Date.now);
  useEffect(() => { const timer = window.setInterval(() => setNow(Date.now()), 250); return () => window.clearInterval(timer); }, []);
  return <div className="teleop-status" aria-label="机械臂模式与录制条件">
    {teleopSummary(groups, connected, now).map(group => {
      const members = <div className="teleop-status__members">{group.members.map(member => <span key={member}>{member}</span>)}</div>;
      const detail = <>{members}
      <p>{group.hint}</p>{group.toggle && <p>{group.toggle}</p>}
      </>;
      if (compact) {
        const modes = [...new Set(group.members.map(member => member.split("：")[1]))];
        return <details key={group.id} data-ready={group.ready}>
          <summary>{group.title}{modes.length > 0 && !group.stale && ` · ${modes.join(" / ")}`}</summary>
          {detail}
        </details>;
      }
      return <section key={group.id} data-ready={group.ready}><strong role="status">{group.title}</strong>{detail}</section>;
    })}
  </div>;
}

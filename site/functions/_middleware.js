// Password gate for every page. Visitors enter only the password (the SITE_PASSWORD
// secret of the Cloudflare Pages project, never in the repository); a signed cookie
// then keeps them in for a week. Without the secret, every request is refused.

const COOKIE = "site_auth";
const WEEK_S = 7 * 24 * 3600;
const encoder = new TextEncoder();

export async function onRequest({ request, env, next }) {
  if (!env.SITE_PASSWORD) return page("Not configured.", 503);
  const token = await sign(env.SITE_PASSWORD);

  if (request.method === "POST" && new URL(request.url).pathname === "/__login") {
    const given = (await request.formData()).get("password") ?? "";
    if (await equal(await sign(given), token)) {
      return new Response(null, {
        status: 303,
        headers: {
          Location: "/",
          "Set-Cookie": `${COOKIE}=${token}; Path=/; Max-Age=${WEEK_S}; HttpOnly; Secure; SameSite=Lax`,
          "Cache-Control": "no-store",
        },
      });
    }
    return page("Wrong password.", 401);
  }

  const cookie = (request.headers.get("Cookie") ?? "").match(new RegExp(`(?:^|; )${COOKIE}=([0-9a-f]+)`));
  if (cookie && (await equal(cookie[1], token))) {
    const response = await next();
    const headers = new Headers(response.headers);
    headers.set("X-Robots-Tag", "noindex");
    return new Response(response.body, { status: response.status, statusText: response.statusText, headers });
  }
  return page("", 401);
}

// Cookie value for a password: HMAC-SHA256 keyed by it, as hex. A login attempt is
// hashed the same way, so the two sides always have equal length to compare.
async function sign(password) {
  const key = await crypto.subtle.importKey("raw", encoder.encode(password), { name: "HMAC", hash: "SHA-256" }, false, ["sign"]);
  const mac = await crypto.subtle.sign("HMAC", key, encoder.encode("omni-site-v1"));
  return [...new Uint8Array(mac)].map((b) => b.toString(16).padStart(2, "0")).join("");
}

async function equal(a, b) {
  const x = encoder.encode(a), y = encoder.encode(b);
  return x.byteLength === y.byteLength && crypto.subtle.timingSafeEqual(x, y);
}

// Line art: bundles of parallel lines that bend 90 degrees at the page edges, in the
// site's orange. Later bundles sit in front of earlier ones (white halo under each line).
const W = 1250, H = 620, GAP = 42, R0 = 69, LINES = 6;

function bundle(cx, cy, fromLeft, fromTop) {
  const sweep = fromLeft === fromTop ? 0 : 1;
  const x = fromLeft ? 1 : -1, y = fromTop ? 1 : -1;
  let d = "";
  for (let i = 0; i < LINES; i++) {
    const r = R0 + i * GAP;
    d += `M${fromLeft ? 0 : W} ${cy + y * r}H${cx}A${r} ${r} 0 0 ${sweep} ${cx + x * r} ${cy}V${fromTop ? 0 : H}`;
  }
  return d;
}

function art() {
  const bundles = [
    bundle(445, 3, true, true), bundle(155, 3, true, true), bundle(1090, 3, false, true),
    bundle(155, 627, true, false), bundle(805, 627, false, false), bundle(1090, 627, false, false),
  ];
  const paths = bundles.map((d) => `<path d="${d}" stroke="#fff" stroke-width="12"/><path d="${d}" stroke="#e8590c" stroke-width="4"/>`);
  return `<svg viewBox="0 0 ${W} ${H}" preserveAspectRatio="xMidYMid slice" fill="none" aria-hidden="true">${paths.join("")}</svg>`;
}

function page(message, status) {
  const note = message ? `<p class="note" role="alert">${message}</p>` : "";
  return new Response(
    `<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="robots" content="noindex, nofollow"><title>Password required</title>
<style>
html,body{height:100%;margin:0}
body{display:grid;place-items:center;font:15px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",Helvetica,Arial,sans-serif;color:#111;background:#fff}
svg{position:fixed;inset:0;width:100%;height:100%;z-index:-1}
form{background:#fff;border:1px solid #111;padding:22px 24px 24px;width:min(340px,86vw)}
h1{font-size:15px;font-weight:600;letter-spacing:.02em;margin:0 0 14px}
.row{display:flex}
input{font:inherit;flex:1;min-width:0;padding:10px 12px;border:1px solid #111;border-right:0;border-radius:0;background:#fff}
input:focus{outline:2px solid #e8590c;outline-offset:-2px}
button{font:inherit;width:46px;border:1px solid #111;border-radius:0;background:#111;color:#fff;cursor:pointer}
button:hover,button:focus-visible{background:#e8590c;border-color:#e8590c;outline:0}
.note{margin:10px 0 0;color:#cf222e;font-size:13px}
</style>
${art()}
<form method="post" action="/__login"><h1>Firmware submission</h1>
<div class="row"><input type="password" name="password" placeholder="Password" autocomplete="current-password" aria-label="Password" autofocus required><button type="submit" aria-label="Continue">&rarr;</button></div>${note}</form></html>`,
    { status, headers: { "Content-Type": "text/html; charset=utf-8", "Cache-Control": "no-store", "X-Robots-Tag": "noindex" } },
  );
}

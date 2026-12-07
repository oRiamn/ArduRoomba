import crypto from 'node:crypto';

function safeEqual(a, b) {
  const ha = crypto.createHash('sha256').update(String(a)).digest();
  const hb = crypto.createHash('sha256').update(String(b)).digest();
  return crypto.timingSafeEqual(ha, hb);
}

/** Is this Authorization header valid for `adminToken`? (Bearer <token>, or Basic with the token as password.) */
export function isAuthorized(authorizationHeader, adminToken) {
  if (!adminToken) return true;
  const h = authorizationHeader || '';
  let given = null;
  if (h.startsWith('Bearer ')) given = h.slice(7);
  else if (h.startsWith('Basic ')) given = Buffer.from(h.slice(6), 'base64').toString().split(':').slice(1).join(':');
  return given !== null && safeEqual(given, adminToken);
}

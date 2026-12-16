export const TEMPLATE_BLOCKED_MESSAGE = '当前模板参数校验未通过，修改尚未生效，请修正或恢复默认后再运行/保存';

export function templateBlockState(session, error) {
  const blocked = Boolean(session && error);
  return { blocked, message: blocked ? TEMPLATE_BLOCKED_MESSAGE : '' };
}

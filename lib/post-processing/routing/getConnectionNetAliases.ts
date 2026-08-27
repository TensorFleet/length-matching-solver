/** Return the routed connection identity plus its net-name suffix, when present. */
export const getConnectionNetAliases = (connectionName: string): string[] => {
  const slashIndex = connectionName.indexOf("/")
  return slashIndex < 0
    ? [connectionName]
    : [connectionName, connectionName.slice(slashIndex)]
}

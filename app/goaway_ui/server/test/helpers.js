import express from 'express'

export function listen(app) {
  return new Promise((resolve) => {
    const server = app.listen(0, '127.0.0.1', () => {
      resolve({ url: `http://127.0.0.1:${server.address().port}`, close: () => new Promise((r) => { server.closeAllConnections(); server.close(r) }) })
    })
  })
}

// routes = (app) => { app.get(...) }
export function fakeServer(routes) {
  const app = express()
  app.use(express.json({ limit: '25mb' }))
  routes(app)
  return listen(app)
}

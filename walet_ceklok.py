'''
Copyright (c) 2019, NVIDIA CORPORATION. All rights reserved.

NVIDIA CORPORATION and its licensors retain all intellectual property
and proprietary rights in and to this software, related documentation
and any modifications thereto. Any use, reproduction, disclosure or
distribution of this software and related documentation without an express
license agreement from NVIDIA CORPORATION is strictly prohibited.
'''

import os
import pathlib
import sqlite3
import time
import threading
import json
import asyncio
import websockets

from isaac import Application, Codelet


import hello_ext
print (hello_ext.greet())

class SiBawel(Codelet):
  def start(self):
    ## Initiate the SQLLite table
    self.sql_con = sqlite3.connect(self.config.database_path)
    self.sql_cur = self.sql_con.cursor()
    self.sql_cur.execute("""
      CREATE TABLE IF NOT EXISTS event_logger (
        timestamp timestamp DEFAULT CURRENT_TIMESTAMP,
        event varchar(255),
        value int
      );
    """)

    self.rx_count_in = self.isaac_proto_rx("PingProto", "count_in")
    self.rx_count_out = self.isaac_proto_rx("PingProto", "count_out")
    
    # This part will be run once in the beginning of the program
    # We can tick periodically, on every message, or blocking. See documentation for details.
    self.tick_on_message(self.rx_count_in)
    self.tick_on_message(self.rx_count_out)

    # Run the websocket server in a separate thread
    threading.Thread(target=self.thread_function, args=(1,), daemon=True).start()

  def run_websocket_server(self):
    async def websocket_server_handler(websocket, path):
      async for message in websocket:
        message_dict = json.loads(message)

        if path == "/get_data":
          self.sql_cur.execute(
            """
            SELECT timestamp, SUM(value) FROM event_logger
            WHERE event=:event
            AND timestamp BETWEEN :start_timestamp AND :end_timestamp
            GROUP BY timestamp / :timestamp_group_divisor
            """,
            {
              "event": message_dict['event'],
              "start_timestamp": message_dict['start_timestamp'],
              "end_timestamp": message_dict['end_timestamp'],
              "timestamp_group_divisor": message_dict['timestamp_group_divisor']
            }
          )
          await websocket.send(json.dumps(self.sql_cur.fetchall()))

      start_server = websockets.serve(
        websocket_server_handler, 'localhost', self.config.server_port)

      asyncio.get_event_loop().run_until_complete(start_server)
      asyncio.get_event_loop().run_forever()

  def stop(self):
    self.sql_con.close()

  def tick(self):
    insert_to_db_data = []
    timestamp_now = int(time.time())

    rx_count_in = self.rx_count_in.message
    rx_count_out = self.rx_count_out.message
    count_in, count_out = 0, 0
    if rx_count_in:
      count_in = rx_count_in.proto.message
    if self.rx_count_out.message:
      count_out = rx_count_out.proto.message
    
    for key, value in {
      "in": count_in, 
      "out": count_out
      }:
      if value != 0:
        insert_to_db_data.append((timestamp_now, key, value))
    
    if len(insert_to_db_data) > 0:
      self.sql_cur.executemany(
        "INSERT INTO event_logger (timestamp, event, value) VALUES (?, ?, ?)",
        insert_to_db_data
      )
    



def main():
  app = Application(
    app_filename=os.path.join(pathlib.Path(__file__).parent.resolve(), "walet_ceklok.app.json"))
  app.nodes["sibawel"].add(SiBawel, "SiBawel")
  app.connect("tracker/Tracker", "count_out", "sibawel/SiBawel", "count_out")
  app.connect("tracker/Tracker", "count_in", "sibawel/SiBawel", "count_in")
  app.run()


if __name__ == '__main__':
  main()  

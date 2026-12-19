/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

// Tests of the header-only ZMQ functions of mrpt_serialization. They live here
// because they need actual CSerializable classes (poses) to send.

#include <gtest/gtest.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/zmq_serialization.h>

#include <cstddef>
#include <memory>
#include <stdexcept>

namespace
{
using mrpt::poses::CPose2D;
using mrpt::poses::CPose3D;
using mrpt::serialization::mrpt_recv_from_zmq;
using mrpt::serialization::mrpt_recv_from_zmq_buf;
using mrpt::serialization::mrpt_recv_from_zmq_into;
using mrpt::serialization::mrpt_send_to_zmq;

std::size_t serializedSize(const mrpt::serialization::CSerializable& obj)
{
  mrpt::io::CMemoryStream buf;
  mrpt::serialization::archiveFrom(buf) << obj;
  return static_cast<std::size_t>(buf.getTotalBytesCount());
}

// Receives one message with the raw ZMQ API, returning its number of parts.
std::size_t receiveAndCountParts(void* socket)
{
  std::size_t nParts = 0;
  bool more = true;
  while (more)
  {
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    if (zmq_msg_recv(&msg, socket, 0) < 0)
    {
      zmq_msg_close(&msg);
      return 0;
    }
    more = (zmq_msg_more(&msg) != 0);
    zmq_msg_close(&msg);
    nParts++;
  }
  return nParts;
}

// A ZMQ context with a connected pair of in-process sockets.
class ZmqSerialization : public ::testing::Test
{
 protected:
  void SetUp() override
  {
    ctx = zmq_ctx_new();
    ASSERT_NE(ctx, nullptr);
    rx = openSocket(ZMQ_PAIR);
    tx = openSocket(ZMQ_PAIR);
    ASSERT_EQ(zmq_bind(rx, "inproc://mrpt_zmq_serialization_test"), 0);
    ASSERT_EQ(zmq_connect(tx, "inproc://mrpt_zmq_serialization_test"), 0);
  }

  void TearDown() override
  {
    for (void* s : {tx, rx, extra})
    {
      if (s)
      {
        zmq_close(s);
      }
    }
    if (ctx)
    {
      zmq_ctx_term(ctx);
    }
  }

  void* openSocket(int type)
  {
    void* s = zmq_socket(ctx, type);
    const int linger = 0;  // Do not block zmq_ctx_term() on unsent messages
    zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
    return s;
  }

  void* ctx = nullptr;
  void* tx = nullptr;
  void* rx = nullptr;
  void* extra = nullptr;  // Optional socket used by a single test
};

}  // namespace

TEST_F(ZmqSerialization, SendRecvWithTypeDetection)
{
  const CPose3D p3(1.0, 2.0, 3.0, 0.1, 0.2, 0.3);
  const CPose2D p2(-4.0, 5.0, 0.6);
  mrpt_send_to_zmq(tx, p3);
  mrpt_send_to_zmq(tx, p2);

  std::size_t len = 0;
  auto obj = mrpt_recv_from_zmq(rx, false, &len);
  auto rx3 = std::dynamic_pointer_cast<CPose3D>(obj);
  ASSERT_TRUE(rx3);
  EXPECT_EQ(*rx3, p3);
  EXPECT_EQ(len, serializedSize(p3));

  obj = mrpt_recv_from_zmq(rx, false, &len);
  auto rx2 = std::dynamic_pointer_cast<CPose2D>(obj);
  ASSERT_TRUE(rx2);
  EXPECT_EQ(*rx2, p2);
  EXPECT_EQ(len, serializedSize(p2));
}

TEST_F(ZmqSerialization, MultiPartMessages)
{
  const CPose3D p(-1.0, 0.5, 2.0, 1.0, -0.5, 0.25);
  const std::size_t n = serializedSize(p);
  ASSERT_GT(n, 2U);

  // Part lengths: single byte, not a divisor of n, a divisor of n, exactly n,
  // and longer than n.
  const std::size_t divisor = (n % 2 == 0) ? 2 : ((n % 3 == 0) ? 3 : 1);
  for (const std::size_t partLen : {std::size_t(1), n - 1, divisor, n, n + 10})
  {
    SCOPED_TRACE(partLen);

    mrpt_send_to_zmq(tx, p, partLen);
    EXPECT_EQ(receiveAndCountParts(rx), (n + partLen - 1) / partLen);

    mrpt_send_to_zmq(tx, p, partLen);
    CPose3D received;
    std::size_t len = 0;
    ASSERT_TRUE(mrpt_recv_from_zmq_into(rx, received, false, &len));
    EXPECT_EQ(received, p);
    EXPECT_EQ(len, n);
  }
}

TEST_F(ZmqSerialization, RecvBufReusesTargetBuffer)
{
  const CPose3D p3(1.0, 2.0, 3.0, 0.1, 0.2, 0.3);
  const CPose2D p2(-4.0, 5.0, 0.6);
  ASSERT_GT(serializedSize(p3), serializedSize(p2));

  mrpt_send_to_zmq(tx, p3);
  mrpt_send_to_zmq(tx, p2, 3);

  mrpt::io::CMemoryStream buf;
  ASSERT_TRUE(mrpt_recv_from_zmq_buf(rx, buf));
  EXPECT_EQ(buf.getTotalBytesCount(), serializedSize(p3));

  // The second, shorter, message must replace the first one:
  ASSERT_TRUE(mrpt_recv_from_zmq_buf(rx, buf));
  EXPECT_EQ(buf.getTotalBytesCount(), serializedSize(p2));
  CPose2D received;
  mrpt::serialization::archiveFrom(buf).ReadObject(&received);
  EXPECT_EQ(received, p2);
}

TEST_F(ZmqSerialization, NoMessageWithDontWait)
{
  std::size_t len = 123;
  EXPECT_FALSE(mrpt_recv_from_zmq(rx, true, &len));
  EXPECT_EQ(len, 0U);

  CPose3D received;
  EXPECT_FALSE(mrpt_recv_from_zmq_into(rx, received, true));
}

TEST_F(ZmqSerialization, RecvIntoWrongTypeThrows)
{
  mrpt_send_to_zmq(tx, CPose2D(1.0, 2.0, 0.5));
  CPose3D received;
  EXPECT_ANY_THROW(mrpt_recv_from_zmq_into(rx, received));
}

TEST_F(ZmqSerialization, SocketErrors)
{
  // SUB sockets cannot send, and PUB sockets cannot receive:
  extra = openSocket(ZMQ_SUB);
  EXPECT_THROW(mrpt_send_to_zmq(extra, CPose2D()), std::runtime_error);
  zmq_close(extra);

  extra = openSocket(ZMQ_PUB);
  EXPECT_FALSE(mrpt_recv_from_zmq(extra));
}

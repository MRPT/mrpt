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
#pragma once

#include <mrpt/io/CMemoryStream.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSerializable.h>
#include <zmq.h>

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace mrpt::serialization
{
// clang-format off
/** \addtogroup mrpt_serialization_zmq Serialization functions for ZMQ (in #include <mrpt/serialization/zmq_serialization.h>)
 * \ingroup  mrpt_serialization_grp
 *
 * Header-only functions to send and receive MRPT objects through ZeroMQ
 * sockets. They work even if MRPT was built without ZMQ, but user code
 * including this header must find libzmq (v3 or above) and link against it
 * and against `mrpt::mrpt_io`.
 *
 * The socket can be a `void*` from the libzmq C API, or anything convertible
 * to it (e.g. cppzmq's `zmq::socket_t`).
 *
 * See example: https://github.com/MRPT/mrpt/tree/develop/doc/mrpt-zeromq-example
 * @{ */
// clang-format on

/** Sends an MRPT object to a ZMQ socket, as one ZMQ message.
 * \param[in] zmq_socket The ZMQ socket.
 * \param[in] obj The object to be serialized and sent to the socket.
 * \param[in] max_packet_len The serialized object will be split into ZMQ
 * "message parts" of at most this length (in bytes). Default=0, which means
 * sending it as a single part.
 * \exception std::exception On serialization or ZMQ errors.
 * \sa mrpt_recv_from_zmq(), mrpt_recv_from_zmq_into()
 */
template <typename ZMQ_SOCKET_TYPE>
void mrpt_send_to_zmq(
    ZMQ_SOCKET_TYPE zmq_socket,
    const mrpt::serialization::CSerializable& obj,
    const std::size_t max_packet_len = 0)
{
  mrpt::io::CMemoryStream buf;
  mrpt::serialization::archiveFrom(buf) << obj;

  const auto nBytes = static_cast<std::size_t>(buf.getTotalBytesCount());
  const auto* data = static_cast<const char*>(buf.getRawBufferData());
  const std::size_t partLen = (max_packet_len == 0) ? nBytes : max_packet_len;

  // zmq_send() copies the data, so the buffer can be freed upon return:
  for (std::size_t offset = 0; offset < nBytes; offset += partLen)
  {
    const std::size_t len = std::min(partLen, nBytes - offset);
    const bool isLastPart = (offset + len == nBytes);
    if (zmq_send(zmq_socket, data + offset, len, isLastPart ? 0 : ZMQ_SNDMORE) < 0)
    {
      throw std::runtime_error(
          std::string("[mrpt_send_to_zmq] Error in zmq_send(): ") + zmq_strerror(zmq_errno()));
    }
  }
}

/** Receives one ZMQ message (all its parts) into a memory buffer, without
 * parsing it into an MRPT object. Users normally call mrpt_recv_from_zmq() or
 * mrpt_recv_from_zmq_into() instead.
 * \param[in] zmq_socket The ZMQ socket.
 * \param[out] target_buf The received bytes, with its read position at the
 * beginning.
 * \param[in] dont_wait If true, fails if there is no message ready to be
 * read. If false (default), blocks until a message arrives.
 * \param[out] rx_obj_length_in_bytes If not nullptr, the message length is
 * stored here (0 on errors).
 * \return false on any ZMQ error, or if `dont_wait` was true and there was no
 * message ready.
 */
template <typename ZMQ_SOCKET_TYPE>
bool mrpt_recv_from_zmq_buf(
    ZMQ_SOCKET_TYPE zmq_socket,
    mrpt::io::CMemoryStream& target_buf,
    bool dont_wait = false,
    std::size_t* rx_obj_length_in_bytes = nullptr)
{
  if (rx_obj_length_in_bytes)
  {
    *rx_obj_length_in_bytes = 0;
  }
  target_buf.clear();

  bool morePartsFollow = true;
  while (morePartsFollow)
  {
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    if (zmq_msg_recv(&msg, zmq_socket, dont_wait ? ZMQ_DONTWAIT : 0) < 0)
    {
      zmq_msg_close(&msg);
      return false;
    }
    if (zmq_msg_size(&msg) > 0)
    {
      target_buf.Write(zmq_msg_data(&msg), zmq_msg_size(&msg));
    }
    morePartsFollow = (zmq_msg_more(&msg) != 0);
    zmq_msg_close(&msg);
  }
  target_buf.Seek(0);

  if (rx_obj_length_in_bytes)
  {
    *rx_obj_length_in_bytes = static_cast<std::size_t>(target_buf.getTotalBytesCount());
  }
  return true;
}

/** Receives an MRPT object from a ZMQ socket, determining the type of the
 * object on-the-fly.
 * \param[in] zmq_socket The ZMQ socket.
 * \param[in] dont_wait If true, fails if there is no message ready to be
 * read. If false (default), blocks until a message arrives.
 * \param[out] rx_obj_length_in_bytes If not nullptr, the object length is
 * stored here.
 * \return The received object, or an empty smart pointer on ZMQ errors.
 * \exception std::exception On errors while de-serializing the object.
 * \sa mrpt_recv_from_zmq_into(), mrpt_send_to_zmq()
 */
template <typename ZMQ_SOCKET_TYPE>
mrpt::serialization::CSerializable::Ptr mrpt_recv_from_zmq(
    ZMQ_SOCKET_TYPE zmq_socket,
    bool dont_wait = false,
    std::size_t* rx_obj_length_in_bytes = nullptr)
{
  mrpt::io::CMemoryStream buf;
  if (!mrpt_recv_from_zmq_buf(zmq_socket, buf, dont_wait, rx_obj_length_in_bytes))
  {
    return {};
  }
  return mrpt::serialization::archiveFrom(buf).ReadObject();
}

/** Like mrpt_recv_from_zmq(), but de-serializes into an existing object,
 * which is more efficient if the type of the received object is known in
 * advance.
 * \param[out] target_object The received object is stored here.
 * \return true if all went OK, false on ZMQ errors.
 * \exception std::exception If the received object is not of the type of
 * `target_object`, or on any other de-serialization error.
 * \sa mrpt_recv_from_zmq() for the rest of parameters.
 */
template <typename ZMQ_SOCKET_TYPE>
bool mrpt_recv_from_zmq_into(
    ZMQ_SOCKET_TYPE zmq_socket,
    mrpt::serialization::CSerializable& target_object,
    bool dont_wait = false,
    std::size_t* rx_obj_length_in_bytes = nullptr)
{
  mrpt::io::CMemoryStream buf;
  if (!mrpt_recv_from_zmq_buf(zmq_socket, buf, dont_wait, rx_obj_length_in_bytes))
  {
    return false;
  }
  mrpt::serialization::archiveFrom(buf).ReadObject(&target_object);
  return true;
}

/** @} */
}  // namespace mrpt::serialization

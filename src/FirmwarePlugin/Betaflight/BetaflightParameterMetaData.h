#pragma once

#include <QtCore/QHash>
#include <QtCore/QJsonObject>

#include "ParameterMetaData.h"

/// Parameter metadata in the MAVLink component metadata JSON format, bundled with the plugin
class BetaflightParameterMetaData : public ParameterMetaData
{
public:
    explicit BetaflightParameterMetaData(QObject* parent = nullptr);

protected:
    void parseParameterJson(const QJsonObject& json) override;
    FactMetaData* _lookupMetaData(const QString& name, FactMetaData::ValueType_t type) override;

private:
    QHash<QString, QJsonObject> _paramJsonByName;
};
